# The ways over the map faster (2026-12-30)

After docs/plans/2026-12-30-map-ways-stand-less.md. The lead (2026-12-30): up to 0.30 m/s empty and 0.25 m/s with a pallet,
one file to switch it off, the arrival error and the touches in the mock beside it, and no new stopping rule for the current.

- `cruise_mps()` (tools/goto_drive.py): 0.30 empty, 0.25 with a pallet (the goal has the loaded outline), 0.20 as before
  in an aisle or a trailer (the goal has a narrow clearance). Backwards the bridge's 0.25 holds as before.
- The start's ramp stays 0.30 m/s², so the starting current should not grow by the ramp; the wheels only turn longer under it.
  To be read off the next truck record: current and battery voltage in the first 1.5 s.
- The permission to drive is unchanged: it already lowers the speed by the distance to what is seen.
- `~/hwday_looks/slow_map`: 0.20 everywhere, read as each goal begins. `--cruise-mps` still sets one speed by hand.

## Results (the mock is easier than the truck)

The same HIL tests on main (8e6538195, before the shorter stands too) and here:

| | main | here |
|---|---|---|
| a whole way empty (72, 3.7 m median), median / p90 | 21.6 / 32.8 s | 16.2 / 26.8 s |
| a whole way loaded (29, 5.4 m), median / p90 | 29.7 / 40.6 s | 24.8 / 33.9 s |
| believed place off the goal on arriving, empty, median / p90 / max | 2.5 / 6.8 / 13.2 cm | 2.6 / 3.4 / 14.9 cm |
| the same loaded | 2.4 / 2.8 / 3.1 cm | 2.5 / 3.1 / 3.6 cm |
| the truck truly off where it was sent home to, 60 rounds, median / p90 | 2.3 / 2.7 cm | 2.5 / 3.1 cm |
| the pallet put down, off its mark, 58 rounds, median / p90 / max | 2.4 / 4.2 / 9.7 cm | 2.5 / 3.8 / 9.8 cm |
| a whole round, 49 that ended in both, median | 152 s | 137 s |
| touched, of 60 rounds | 0 | 0 |

In the path follower alone: 6 m straight 30.9 s at 0.20, 25.1 at 0.25, 23.5 at 0.30; the arrival at most 3.7 cm off at the 90th of a hundred (3.1 before), 1.3 deg;
aside on the way at most 5.8 cm (3.4 before).

The bridge's own cap for obstacles is not raised: with its usual setting the empty truck goes forward at 0.268 m/s, not 0.30, for the stopping distance it keeps
(25.6 cm); loaded 0.25 (23.8 cm; 19.0 cm at 0.20). With `--obstacle-stop` it is about 0.20 as before.
