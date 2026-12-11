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

## 2. What the operating bridge already does

The operating bridge picks numba at start (`teleop_bridge.start_kernels`, 2026-12-07: `kernels.prefer_compiled` +
`warm_up`), and the Jetson venv has numba (desk rehearsal 2026-12-07: `kernels: numba (warm-up 0.4 s)`). The e2e
harness builds the `Bridge` directly and never calls it, so the tests above ran the `reference` kernels. Laptop, both
directions, warmed-up numba: 3 arcs 5 ms, 7 arcs 10 ms, 11 arcs 16 ms (the plain `numpy` kernels are slower than the
reference here: 86 / 154 / 214 ms).

The real truck asks more arcs: margin 0.04 1/m and the steering table's +-1.515 1/m give 3-4 arcs straight, 34 arcs
when the bundle spans straight and one end, 65 at the configured limit (Codex r1). Laptop numba, both directions:
34 arcs 27-48 ms, 65 arcs 52-94 ms. The Jetson factor is not measured (lead's working figure 3-4x).

## 3. Options weighed (Codex r1)

- (a) vectorising `footprint_cells` / `_parts_reach` further: an equal result needs the existing batch's arithmetic and
  cell order (a heading-bin offset cache is not equal); at most about 2.2x on the observed cycle. Below numba, which
  the operating bridge already runs -- dropped.
- (b) installing in a worker thread and reusing the previous installation is **not** the same as a late scan: the
  previous installation said 0.155 m/s ok where the new snapshot with a box said 0.054 m/s occupied, at the same pose
  and time; a changed curvature range leaves arcs unchecked, and the send gate trusts `_perm_arcs` as the checked range.
  A `permit_pending` 0 in the other direction cuts the output while the speed sign is unsure, and in DEGRADE may enter
  `_obstacle_zero`. Not taken as written; a redesign would bind generation, snapshot, direction, checked curvatures and
  the motion since the computation to the result, and put the extra delay into the stop model.
- The GIL's 5 ms switch interval is a target, not a bound.

## 4. Plan

1. **Measure first (this PR).** The cycle record carries the bundle's arc count per direction and the install time of
   the cycle (main-thread CPU and wall); the e2e harness takes `start_kernels()` like the operating bridge, so the
   tests measure what runs. Hardware-day line in `docs/plans/2026-12-08-real-hwday-operating-lines.md`: after a teleop
   drive with straight, half and full steering, read from the record the kernel, the arc counts, the `cycle_gap_ms`
   maximum, the count over 40 ms in any 1 s armed window (3 there is `loop_slow`), and the DRIVE send interval
   maximum. Recorded, not a stop.
   Tools: `tools/hwday/permit_install_bench.py` times the install, both directions, on the real permit and the
   operating kernels at 3 / 18 / 34 / 65 arcs (laptop numba: 4 / 21 / 39 / 75 ms); it runs as a step of
   `tools/hwday/jetson_compute_cost.sh`, so the Jetson's numbers need the Jetson on and the truck idle, not a drive
   (lead 2026-12-11). `tools/hwday/teleop_cycle_summary.py` reads a drive's record.
2. **Then decide on the numbers** (lead): if the Jetson's install at the arc counts actually used passes the cycle
   budget, the choice is between a redesigned asynchronous install (the bindings above) and asking fewer arcs inside a
   wide bundle (changes the safety check; needs its own margin validation). Neither is started before the Jetson
   numbers.

## 5. Self review

- Codex r1 (adversarial): P1 (b) is not a late scan -- adopted, (b) not taken as written. P2-1 measure the operating
  kernels before (a) -- adopted (numba numbers above; (a) dropped). P2-2 arc counts on the real steering table --
  adopted (34 / 65). P2-3 heading-bin cache not equal -- moot with (a) dropped. P2-4 permit_pending in the other
  direction -- adopted into the (b) conditions. P2-5 GIL wait not bounded -- adopted.
