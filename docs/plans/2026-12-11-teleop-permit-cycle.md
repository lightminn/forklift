# Teleop scan permit: one cycle past the MCU's command timeout (2026-12-11)

Lead assignment 2026-12-11 (high priority): find what makes a teleop cycle take about 100 ms, take the heavy work out of
the main loop with a simple fix, and add a hardware-day line that records the loop cycle's maximum during teleop.

## 1. What was seen

- `test_teleop_bridge_degrade_e2e::test_with_the_advisory_the_same_box_is_shown_and_the_wheels_turn` fails on the
  laptop on 924a31796 (before #912) 4 of 4 runs, and on main 2 of 4. In every failed run one cycle took 88-98 ms; the
  MCU's command timeout (100 ms) then stopped the truck (`COMMAND_TIMEOUT` -> STOPPING -> host `mcu_stopping`). ws1 job
  27495 failed it too.
- cProfile of `Bridge.cycle` (two runs, 857 and 917 cycles): p50 10-11 ms, p99 25 ms, one cycle each at 108 / 121 ms.
  That cycle is `real_teleop._output` -> `output_direction_check` -> `direction_limits` -> `limit_fn` x2 ->
  `ScanPermit.__call__` -> `BundlePermit.limit` -> `DrivePermission.update` (`check_path`) x6: about 95 ms. Inside it,
  `footprint_cells` (numpy `meshgrid` per pose) about 33 ms and `_parts_reach` about 33 ms.
- `BundlePermit` installs a direction's arcs again whenever the snapshot changes (every published scan layer, up to
  10 Hz), the bundle's grid ends move, or 0.25 m was driven. `direction_limits` asks every direction the measured speed
  may have (`speed.directions` is `[1, -1]` while the sign is not trusted), so both directions are installed in the
  same cycle.
- Install cost for both directions on the laptop (snapshot from the unit World, median of 5): 3 arcs 53-56 ms, 7 arcs
  107-116 ms, 11 arcs 164-194 ms, nearly independent of the check speed (0.1-0.5 m/s). The arc count follows the
  bundle's width: measured vs commanded curvature plus the margin, on a 0.05 1/m grid -- a turning truck asks more
  arcs.

So any teleop drive (plain or DEGRADE; the permit is the same) that steers while a new layer arrives spends 100-200 ms
in one cycle on the laptop. The Jetson is slower. Past three slow cycles the core's own `loop_slow` stops the truck
too (the harness turns that off). The 12-08 truck day's `COMMAND_TIMEOUT` stops may have had this in them as well as
the Wi-Fi.

## 2. Options

(a) Same results, less cost: vectorise `footprint_cells` and `_parts_reach` over all poses of a path (one array op per
path instead of a `meshgrid` and a list per pose), and cache the footprint cell offsets per heading bin. Outputs must be
identical to the current code (a test compares them over the existing permission fixtures). Expected 3-5x; scaling with
the arc count stays.

(b) Install off the main loop: the main loop posts (snapshot, pose, curvatures, direction, check speed) to a worker
thread and keeps using the last completed installation, advanced by the distance driven, as it already does between
installs. Its evidence ages through `evidence_max_age_s` as a late scan would. A direction with no installation at all
is held at 0 (`permit_pending`). The GIL still serialises the Python parts: the main loop waits up to the switch
interval (5 ms) per acquisition instead of the whole install.

(c) Fewer arcs (a coarser grid between the ends, or only the ends): changes the safety check itself -- not proposed.

## 3. Proposal (tentative)

1. (a) first: no behaviour change, testable by equality. Then measure again on the laptop (11 arcs both directions).
2. If (a) leaves more than about 40 ms for 11 arcs (the Jetson being 2-3x slower would then still pass 100 ms), do (b)
   as a second PR with its own review.
3. Hardware day: a line in `docs/plans/2026-12-08-real-hwday-operating-lines.md` -- after the teleop drive, read the
   record's `cycle_gap_ms` maximum and count over 50 ms and over 100 ms; record them with the steering used. Recorded,
   not a stop (attempt over refusal).

## 4. Self review

To be filled after the reviews.
