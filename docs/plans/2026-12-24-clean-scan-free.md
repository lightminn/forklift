# Clearing under the body on a clean scan

Lead decision 2026-12-24. Replaces nothing of row 4b (`docs/plans/2026-12-03-real-full-pipeline.md`); it is what runs on a
truck without a lift height reading.

## Why

After a move of a few centimetres the cells the truck stood on are unknown, and the permission waits for a scan that sees
them. On a straight this does not matter; on a curve the truck stops and starts at nearly every scan. In the whole run with
the truck's lift, 7.9 m loaded took 214 s: the straight parts at the commanded 0.06 m/s, the curves at about 0.03, every
hold with `unknown` cells at the truck's own edge.

Row 4b clears them on the beams, but asks for the lift's height, because a raised load can stand in the beams. The truck's lift
has no encoder, so that check is off on every scan. But a load in the beams sends them back from inside the outline, and the
scan shows that by itself.

## Rule

`grid.inside_free_observed: clean_scan`. A scan frees the cells wholly inside the outline on its own beams when all hold:

- one travel segment over the whole scan: `observe`, `approach`, `transport` or `return_home`, no job pending;
- the board reported no lift duty since 0.5 s before the scan, and a STATE was heard past its end;
- no beam came back from inside the outline (a source that says "too close" counts too).

Else that scan clears as before. No refusal, no stop, no warning and no handwork is added. It is not a row 4b approval: the
start warning and the teleop-assisted return read both cargo states as not approved, as today.

## Evidence that the truck does not see itself

`data/a2m12_check/7a3_2026-12-22_122759`, the LiDAR on the truck: 1,108 scans, 950 with no return inside 0.85 x 0.50 m. The
other 158 come in 11 stretches of 0.1 to 3.4 s, so they are something passing, not the truck. The forks' height then is not
recorded; a part or a load that did come into view would return from inside the outline and turn the rule off.

## Limits (Codex review, 2026-12-24)

- The real scan conversion drops a return under the driver's 0.05 m minimum, so something that close to the lens does not turn
  the rule off. Its own beams clear nothing; the others did pass. From 0.05 m on a return reaches the check.
- A load that swallows its beams gives no return. Those beams already clear the cells beyond the truck today; now the cells
  under it too.
- FREE cells live 0.35 s, so the last approach scan's may still be used just after the insertion starts. They are cells its
  beams crossed. The insertion takes no new ones.

## Measure

The 25 degree whole run with the truck's lift (driven by time), against the same tree with `false`.
