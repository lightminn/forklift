# The autonomous survey's handover match (2026-12-22)

Lead 2026-12-22: approved as recommended (14 m, count by wall, the stands of the operator's drive matched too), as its
own PR before the operation's steering-play compensation. The matcher's 0.6 and its denominator stay.

## What went wrong

The autonomous survey starts at M3, where the operator left the truck, and places M3 against one look taken at the
start T. On the lab1 record (`data/jetson_check/2026-12-22/map_lab1`, kept locally) M3 stands 6.1 m of path from T and
the standing scans matched 0.23 of their points at 8 m and 0.43 at 14 m, of the 0.6 wanted: the survey would have ended
`t_reference_unmatched` before its first leg. The pose the match found was right to 7 cm. Two reasons:

- most of what M3 sees, T did not see;
- a point counts when a reference point lies within 5 cm, but beams half a degree apart stand 9 cm apart on a wall 10 m
  away, so a far wall counts as unmatched where it is matched.

## What changes

1. The survey's looks match to 14 m (`EXPLORE_MATCH_RANGE_M`); the map still marks to 8 m.
2. `StandingMatchConfig.count_by_wall`: a point also counts when it lies within 5 cm across the reference's surface and,
   along it, within 1.5 times the gap between the beams that drew that reference point. Survey only. The goto's
   reference is a map without beams and its judgement is unchanged.
3. `hand_look`: while the operator drives to M3, a stand 0.5 m or more from the last matched one is matched, up to three
   tries, and joins the reference when accepted. A refused one changes nothing and takes none of the handover's tries.
   The looks are matched one after another in the drive's order and belong to the odometry they were taken at, so a match
   slower than the stand still counts; the lease is asked once they are answered. A look that breaks is recorded as
   `failed` and the next ones go on.
4. `rival_share` (0.75, with `count_by_wall`): a place elsewhere whose share is at least this much of the taken one's
   speaks against it, also when it is not good enough to be taken itself (short of information, below 0.6, or never
   settled). In a room that repeats, the true place was such a one and the wrong place stood alone.

## Measured on the two real records

Every pair of places 0.5 m apart along the drive, seven starts each, 14 m. Right: within 10 cm and 1 degree of the SLAM
track; wrong: past 20 cm or 2 degrees. The SLAM track comes from the same scans, so it is a comparison, not the truth.

| | right ones | taken now | by wall (chosen) | only what was visible before, 0.7 |
|---|---|---|---|---|
| lab1 | 2706 | 885 | 1789 | 2014 |
| practice, 12-21 | 630 | 421 | 540 | 630 |

None of lab1's 47 wrong ones was taken by any of the three; the highest shares were 0.44, 0.51 and 0.59. All 47 came
from starts moved on purpose. Counting only what was visible before was not taken: Codex built a case from the lab1 record
0.89 m off that it accepts at 0.71 (points pushed behind a wall leave the denominator); by wall it is refused at 0.55.

The handover itself, 40 random choices of three scans at each stand (`T` to `M3`, the code as merged):

| | lab1 | practice, 12-21 |
|---|---|---|
| before (8 m, M3 alone) | 0/40 | 40/40 |
| 14 m, by points | 21/40 | 40/40 |
| 14 m, by points, then 8 m again | 21/40 | 40/40 |
| this change | 40/40 | 40/40 |

On lab1 the lowest share taken is 0.66. With M3 alone, without the stands on the way, 14 m by wall reaches 19/40: the
stands are needed.

## Simulated surveys

A hand drive T, M1, M2, M3 with drifting odometry, then the survey; 50 seeds a room; the virtual truck has the steering
play, friction and repeat error. Script: `docs/validation/2026-12-22-explore-handover-match/`. Results:
`docs/validation/assets/explore-handover-match/` (this change at 75298bd4a; the other column at 8ba6767a9).

| surveys that ended at the handover | 14 m by points, then 8 m | this change |
|---|---|---|
| the site's room | 0/50 | 0/50 |
| wide, 14.5 x 12 m, five boxes | 50/50 | 0/50 |
| long hall, teeth every 1.5 m | 50/50 | 0/50 |
| long hall, thin teeth 0.4-0.8 m apart | 50/50 (8 m only: 50/50) | 8/50 |

No match taken was wrong (past 15 cm or 1.5 degrees; the worst were 7 cm and 0.4 degrees) and nothing was touched. In
the thin teeth two more surveys ended `match_lost` on the way. The eight were refused as `ambiguous` or `not_unique`: the
teeth look alike and the match says so. At 8ba6767a9, before the rival rule was widened, it was one in 50. The wider rule
stays: Codex built rooms where a place 53 and 59 cm off was taken without it.

After these runs the matcher did not change. What changed is when a stand matched on the drive stops counting as the
truck's place (09636a17b).

## Review

Codex, six rounds on the code. Rounds 1 to 3: wrong places taken in repeating rooms, the order and the tries of the drive's
looks. Rounds 4 and 5: a truck that moved between the match and the handover, now told by the metres driven. Round 6: no
new P1 or P2.
