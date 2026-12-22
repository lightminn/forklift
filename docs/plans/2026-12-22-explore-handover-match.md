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
