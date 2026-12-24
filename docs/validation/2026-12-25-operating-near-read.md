# The operating run's near read on the truck's own depth frames (2026-12-25)

What was asked (lead, 2026-12-25): the operating run reads the pallet and corrects the insertion from the truck's first
run, with what already works there. Its near read (`bundled_decision.c_decide`) and the round tool's
(`tools/hwday/pallet_look.py`) use the same fit; do they put the same pallet at the same place?

Frames: the truck's saved depth of 2026-12-21 (`pallet/raw`), 12-22 and 12-23 (`first_round`, `evening_reads`,
`turned23`), 329 frames of 28 looks. 2026-12-24 left logs only, no depth. The truck was not used for this.

## The camera's place

The round tool reads through the nominal mount and then sets the reading onto the tape (its `teach.json`:
-43.2 mm forward, +11.7 mm left, -0.073 deg, taped 2026-12-21). The operating run read through the nominal mount alone,
4 cm off. `config/real/depth.yaml` now carries the same three numbers as `mount.taped`, for the operating reader only.
On the 19 frames both read, the two differ by 0.04 mm / 0.05 mm / 0.01 deg in the middle and 0.18 mm / 0.11 mm /
0.11 deg at most: the sign is right and it is not put on twice.

## Reads that doubt the legs' depth alone

On the seven looks of the evening of 12-23 the round tool read 9-12 of 12 frames and went in; the operating decision got
none or one vote. In those frames the face fits and only the legs' 14 mm set-back is lost in the depth's noise
(`setback_mismatch`), which the operating decision never counted. With `openings_apart` (the near look's rule) it now
counts them where fewer than two frames are sure and at least half agree, with the warning `c_legs_unseen`; whatever
else is said against a read (a filled face, seen through, the floor, an opening blocked or not seen) keeps it out of that
half. A second place read the same way counts as a second pallet, as it does among sure reads.

| look | round tool frames | operating before | after | difference (along, lateral, heading) |
|---|---|---|---|---|
| now_183200 | 12 / 12 | 1 | 12 | -0.1 mm, 0.0 mm, +0.12 deg |
| now_183358 | 11 / 12 | 0 | 11 | +0.1 mm, 0.0 mm, -0.25 deg |
| now_183443 | 9 / 12 | 0 | 8 | +0.1 mm, +0.1 mm, -0.24 deg |
| now_183506 | 11 / 12 | 1 | 11 | +0.1 mm, 0.0 mm, +0.24 deg |
| now_183634 | 11 / 12 | 1 | 9 | -0.1 mm, +0.1 mm, -0.03 deg |
| t23_190936 | 11 / 12 | 1 | 9 | -1.3 mm, -0.1 mm, -0.09 deg |
| t23_191050 | 12 / 12 | 1 | 12 | -0.3 mm, 0.0 mm, -0.22 deg |

The looks with sure reads are as they were, within 0.1 mm and 0.15 deg, but one of 12-21 at a lens distance of 0.44 m
(4 frames, spread wide): 10.5 mm along, 0.3 mm lateral. What the round tool did not read, the operating run does not
read either.

Not shown by this: how the reads do while the truck drives, and the compute time on the Jetson.
