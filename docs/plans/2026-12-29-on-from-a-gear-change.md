# On from a gear change, not all of the way anew

The lead, 2026-12-29: in the mock's 2.50 m aisle (seed 0) a gear change was stood at 2.1 cm and 3.0 deg off, near the end of the way to
the pallet; the way was searched anew and the new one, 37 legs, took 245 s more. Asked: join the rest of the way on.

## What it was

Nothing had to be joined. Both times the record has it the truck had been let go on from that stand by the next leg's own checks,
and then the program ended the way itself:

1. **The mock.** Let go for its heading miss (`cusp_pending`), the next leg, where it ends at another gear change as every leg of a turn
   in an aisle does, was stopped on the same tick for the first one's miss: the tick's result still said `cusp_pending`. Asked again, it
   was measured against the next leg's end, 8 cm off, and refused. Now the release takes the miss with it.
2. **The truck**, 2026-12-28 23:10 (m1), 1.6 cm and 3.4 deg off: in the second between the release and the first command the LiDAR
   corrected the pose by 8.9 mm. Over 2 mm a B's way ended, as the leg had been checked from the old pose. Now it is checked again from
   the new one (the same bounds, 3 cm and 0.070 rad or 0.05; steering, other pallets, field, obstacle map) while the truck stands, some
   tenths of a second. Refused, it ends or is replanned as before.

No bound and no collision check is changed.

After a review (Codex): the check begins anew only where the pose moved over 5 mm, so one that swings by 3 mm is driven from; the
obstacle map's refusal is asked again, not taken at its first word; the stand is no stall of the next leg. Two ends of it:

| | the pose never rests | a pallet stands on the next leg |
|---|---|---|
| what it is for | a leg started from a place it was not checked from | the LiDAR passes over a low pallet: nothing later stops the truck |
| already there | a replan at once at the first 2 mm | the leg was not checked anew, and with no replan left it started |
| value | 5 s, the time a stop off its way stands before its replan | the plan's own keep-off |
| passes | driven from there | asked again only by the replan |
| stays | a stop replan; none left, the leg starts as before | a stop replan; none left, `cusp_off_tolerance` |
| costs | none in the truck's record (one correction in that second) | none in the record |
| tests | `..._swings_about_a_little...`, `..._never_rests...` | `..._never_driven_into...` |

## The truck's records of 2026-12-28

In about 100 ways to a pallet over 3 h, with free room around: two begun anew after a gear change off, at 16:27 (0.0537 rad, over the
0.05 rad of then; 0.070 rad since) and 23:10 (above). The new ways took 90 s and 18 s. Both go on now.

## What is left

A stand over 3 cm or 0.070 rad off, or a next leg not free from there, is still a new way. Joining on to a later leg is for that
case; it is not made while no record has it.
