# Too close and no way to the stand: back off, read the pallet, ask again

Follows `2026-12-27-too-close-start.md`. Lead 2026-12-27: "read, then search again, and short shuffles", and where the pallet is
not whole in the picture "first straight back as far as there is room, and read from there".

**What was missing.** The place a person puts on the map is a few centimetres and degrees off. The stand is on that place's own
axis, and the rectangle kept off is grown by 0.12 m and 15 degrees. Put 5 cm and 3 degrees off, with something 1.6 m or less
behind the truck, no search has a way (planner, 2026-12-27; mock runs with 0.30 to 2.5 m behind all ended
`prepare:known:approach:invalid_goal` or `no_path`).

**Now**, only where the truck starts inside the pallet's keep-off and every search had no way:

1. The approach is the straight back alone (`plan_approach(read_half_rad=)`): out of the keep-off and on until both ends of the
   face are within 38 degrees of the lens' axis, or as far as there is room. Warning `b_reads_first`.
2. The loop looks from there by itself with the far read (stage B). C reads nothing at 1 m; B read 12 of 12 frames at 1.10 m
   on the truck's record, and in made scenes with the pallet 45 cm aside from 0.80 m on (camera session, 2026-12-27; no
   frame of the truck has a pallet aside this near). Not read twice: the person, `not_read_back`.
3. The pallet is registered where it was read, and what is kept off is its outline with a near read's error (0.10 m, 5 degrees:
   `RELOOK_FALSE_M`, what the relook's own moves keep off). The read is right to a few centimetres and the map moves by up to
   0.075 m meanwhile. The rest of the grown rectangle stood for the truck beside its way: that is asked of the truck's
   own place in every cycle (`_b_sweep_at`), with the stop's reach, as before.
4. Straight before the pallet already (the room beside the blades as at the insert's own judgement, `_in_line`): no way is
   looked for; C from there, and nearer as its relook needs. Otherwise the way is asked again. Where the searches have none, short turns (`spot_turn`, 60 s a try at most, on the grid as seen from near at the permission's clearance): `b_short_turns`.
5. From the stand C reads it and goes in as ever.

Planner, tips 20 cm before the face, 45 cm aside, a box 0.55 m beside the pallet: 0.55 m behind no way, 0.80 m and more a way.

With the one press a way that leaves the area drawn is now taken with the area drawn around it, as a way redrawn on the
road already was (`b_area_next`). Refused and searched for again, short turns gave another way each time: four in 171 s, and
the person was called (mock, 1.3 m behind).

What the read has beside the pallet, and what was seen before and this read does not have, is kept off by the way asked anew
(`Recognition.read_again`); a later move's stand keeps the face read (`read_face`). The short turns' own time out is not
"late": a held stop's replan would ask for the same two minutes again and again (Codex, one round, all three).

**Mock runs** (the truck's model, slowed as the Jetson; fork tips 0.20 m before the face; a box behind, one beside):

| pallet | behind the truck | result | time | pallet put down | home |
|---|---|---|---|---|---|
| straight ahead | 0.75 m | done | 398 s | 4.0 cm | 3.4 cm, 0.8 deg |
| straight ahead | 0.55 m | backs off, reads, in line; the insert's plan is refused where it stands (`invalid_start`) | | | |
| straight ahead | 0.45 m and less | no room to back off | | | |
| 45 cm aside | 1.3 m | done | 599 s | | 3.6 cm |
| 45 cm aside | 1.0 m | done twice | 617, 541 s | 2.3, 3.0 cm | 3.3, 3.2 cm, 0.1 and 0.6 deg |
| 45 cm aside | 0.75 m | reads, then no way | | | |

**Left.** The insert's plan from 0.55 m behind; the way at 0.75 m, 45 cm aside.
