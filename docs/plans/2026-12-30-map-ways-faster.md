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

(to fill)
