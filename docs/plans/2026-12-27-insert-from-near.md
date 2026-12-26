# The way in, planned where something stands close behind

Follows `2026-12-27-too-close-read-first.md`. Mock run, the pallet straight ahead and something 0.55 m behind the truck: it backed
off 0.27 m, read the pallet, was in line, went 6 cm nearer and C read it. The insert's plan then ended `approach:invalid_start` where
the truck stood: what stands behind was 0.34 m away, its marks on the map reach out to about 0.35 m, and the plan keeps
0.10 m from marks. The drive permission asks 0.06 m on the same marks.

The legs after the extract (`2026-12-25-return-in-narrow.md` 5) and B's approach already ask once more at the permission's
clearance where there is no way at the planner's own. The approach, its last straight and the insert of `plan_transport` now do
too. The pallet itself is kept as far from as before (its rectangle grows by the difference). The extract has no clearance
on a grid already. Without `permit_clearance_m` (the simulator's runs) nothing changes.

**The straight back to read from is drawn where the truck stands when it is taken** (`_b_back_from_here`). In a second run at 0.55 m
the localization had moved by a centimetre in the 16 s of the search. The truck steered after that on 0.17 m of way, wheels hard
over, stood turned by 1.5 degrees and was no longer straight before the pallet; to turn again there was no room. It is driven on
the correction it was drawn with (`b_held_whole`, as the relook's own moves): in a run at 0.65 m the next one, taken as the
truck set off, was 1.4 cm aside and was steered after the same way.

**Straight in, refused for something low** (`blade_way_blocked`): C's own way is asked for, as where straight in had no way. A way
found at 0.06 m would else have ended a mission that went on before (Codex).

**The extract, stopped just before its end by what nobody has seen.** Two of the four runs at 0.55 m had the load on the forks
and stood 2.4 and 3.3 cm before the extract's end until the stage timed out. The way left was seen free to its end. What
refused was the stop arc, 6 cm long: it met two cells past that end, in the corner between the box behind and the one beside,
which the LiDAR sees only now and then. The truck had never been on them, so counting the way it had come in by as free does
not help. The extract now ends there after 5 s without progress, as the legs' last 5 cm do when the leg end's slack holds them
(`2026-12-08-real-leg-end-creep.md`): a warning (`endpoint_off_tolerance`) and the transport from where the truck stands, which
looks for its way from there. Only in the last 5 cm, only for cells not seen; something seen there, or not seen on the way
itself, is waited for as before.

Mock runs with all of it (the real truck's settings, slowed to the Jetson), the pallet straight ahead:

| something behind at | run | end | took | extract ended early | put down off by |
|---|---|---|---|---|---|
| 0.55 m | `s1_d0_055b` | complete, home | 347 s | 2.4 cm before its end | 3.5 cm / 0.9 deg |
| 0.55 m | `s1_d0_055c` | complete, home | 352 s | 3.0 cm before its end | 1.7 cm / 0.4 deg |
| 0.55 m | `s1_d0_055d` | complete, home | 375 s | 3.2 cm before its end | 3.9 cm / 0.9 deg |
| 0.65 m | `s1_d0_065` | complete, home | 363 s | no | 3.3 cm / 0.4 deg |

Not covered: one pallet taken back and forth between (3.6, 0) and (6.6, -1.5) turned by -90 deg. The second time the approach
backs past the pillar's corner and stands for good on the way to its last cusp: a cell 12 cm off the pillar's face is not seen,
the stop arc meets it, and a new plan is refused at once because the truck stands within the clearance of it
(`approach:invalid_start`, five times). The same as the return beside a pillar.
