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
