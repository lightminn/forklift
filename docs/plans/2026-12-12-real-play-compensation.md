# The real truck's steering play countermeasure (lead 2026-12-12)

Status: plan, Codex review pending. Follows `docs/plans/2026-12-10-sim-real-defects.md` 3.1b / 3.4 (the real form
left "a separate decision with 3.1b") and `docs/plans/2026-12-11-play-learner-record-only.md`.

## 1. The question

The simulation lowers the planner and tracker curvature by the play's reach (3.4: `kappa(dmax - h) / kappa(dmax)`,
then the 0.84 margin) because there the steering command limit is the wheel's own end: no command past it exists. On
the real truck the binding limit is a software cap, far inside the mechanism:

- mechanism ends measured +-30.32 deg (0.529 rad, 2026-12-08), steering map +-45 deg (ideal bicycle, unmeasured);
- AUTO capped at `auto_curvature_inv_m` 0.3616 1/m = q 0.234 rad (`atan(0.3616 x 0.66)`);
- play `STEERING_BACKLASH_RAD` 0.117 rad (provisional), half play h 0.0585.

With the play taken up, a motor-side q of 0.234 leaves the wheels near 0.234 - h = 0.176 rad: 0.270 1/m against the
0.3616 the planner and tracker assume (75 %) -- the same "command on its limit, no margin" that broke the simulated
tours (26811, 26860). Two forms:

| | (A) lower the curvature (the simulation's form) | (B) keep the cap, let the inverse command past it by the half play |
|---|---|---|
| planner / tracker curvature | 0.3616 x tan(0.176)/tan(0.234) = 0.270 1/m | 0.3616 unchanged |
| motor-side q at full turn | 0.234 | up to 0.234 + h = 0.293 (inside 0.529 by 0.236) |
| narrow cases | the 0.84 CPU run (0.1917) lost A-D C, D, B0; 0.75 loses more | unchanged |
| needs the play known | no (a fixed rule from h) | yes -- a wrong h over- or under-steers by the error |
| change to the operating curvature | yes (runs29 + HIL, lead condition 2) | no |

**Recommendation: (B)**, default off, the half play from the hardware day's measurement (row ④) or the 3.1b learner
once its record-only values agree with it. (A) is kept only for a play the inverse cannot cover (3.1b out of scope:
h 0.15 rad -> 0.234 + 0.15 = 0.384, still inside 0.529, so on this truck the inverse covers it; (A) would be needed
only if the mechanism end came within h of the cap).

## 2. Where each value binds today (main 8d754bb3c)

| Value | Defined | Read by | Binds | Under (B) |
|---|---|---|---|---|
| steering map, +-0.7854 rad, ideal bicycle | `vehicle.yaml` `steering_map` | `RealVehicle.steering` (q <-> curvature) | q range; `FW_STEER_MIN/MAX_RAD` (`tools/real_vehicle_header.py`) | unchanged |
| mechanism ends +-0.529 rad (measured) | `vehicle.yaml` comment only (2026-12-08) | nothing | the wheels stop physically | new field `steering_control.mechanism_end_rad` {value 0.529, measured: true}: the inverse's ceiling |
| `command_margin_rad` 0.0031 | `steering_control` | `RealKinematics._command_q` (map ends minus it), `FW_STEER_COMMAND_MARGIN_RAD` | a new q target | unchanged; the compensated q also goes through `_command_q` |
| `auto_curvature_inv_m` 0.3616 (q 0.234) | `steering_control` | `auto_command_curvature_range` -> `real_run.planning_settings` (planner, travel, tracker caps), `real_autonomy` assembly check (`curvature_beyond_steering`), `real_loop` safety kappa bound, `tools/bridge_scan.py` | curvature only; q itself is never clamped at 0.234 | the curvature cap stays; the motor q may exceed 0.234 by at most the half play |
| `STEERING_BACKLASH_RAD` 0.117 | `real_vehicle.py` constant | `real_loop` safety bound widening, teleop, corrected odometry play detector, the learner's `max_half_rad` (h/2) | bounds, not commands | unchanged (a bound >= the play); the inverse's own h is a separate measured value, refused if > this / 2 |
| `creep_threshold_rad` 0.05 | `steering_control` | core creep on `target - measured q` | AUTO speed | already reads the compensated target (core 8900 before 8904) |
| `steering_rate_rad_s` 1.0 | `steering_control` | q slew; premise S1 | target step | a side change adds a step of 2h, slewed like any other |
| `steer_play_learn` "off" | `real_autonomy.FEATURES_OFF` | core 8900 (`steer_play_target`) | the inverse | the option below; today it would also crash: the real `drive_geometry` is None and `steer_play_target` reads `drive_geometry.max_steering_rad` |
| legacy odometry pose | `RealOdometry` (motor q x wheel distance) | travel judgements, the uncorrected pose | -- | turns with the motor q, which (B) moves h further from the wheels (already 0..h off today); the gyro-corrected pose is unaffected |

## 3. The default-off option (to fill on the hardware day)

D1. `vehicle.yaml` `steering_control.play_compensation`: `{mode: off, half_up_rad: null, half_down_rad: null,
provenance: {source: null, measured: false}}`, and `mechanism_end_rad` (0.529, measured). Hashed into the calibration
ID like the other steering_control fields. Modes:
- `off` (default): today's behaviour exactly -- no inverse, the core's `steer_play` stays None.
- `fixed`: the learner with its halves fixed at the measured values (learning off: `learn_m` 0), per side as row ④
  measures them (unloaded; loaded if measured).
- `learn`: the 3.1b learner live on the gyro input, starting from the measured halves when given; only after the
  record-only comparison passes (3.1b condition).

D2. The ceiling: the inverse's motor q is clipped at `min(q_auto + h_side, mechanism_end_rad - command_margin_rad,
map end - command_margin_rad)` per side, where `q_auto` is the angle of `auto_command_curvature_range`. The core takes
it from the real vehicle (not `drive_geometry.max_steering_rad`, which is None there). The learner's existing `limit`
argument carries it.

D3. Refusals before ARM (assembly check): `fixed` with a half missing, negative or above `STEERING_BACKLASH_RAD / 2`
(the bounds still assume the provisional backlash) or with `provenance.measured` false; `learn` without a qualified
IMU; `q_auto + h` above `mechanism_end_rad - margin`. Off: no check changes.

D4. Scope as in the simulation: AUTO path-following phases only (`STEER_PLAY_PHASES`), never pocket, near tracking,
holds or teleop (teleop already reaches the ends). The planner and tracker curvature do not change in any mode.

D5. Records: the mode, the halves, the clipped ticks (`saturated`), and per leg the tracker's commanded vs gyro-measured
curvature (the 3.1b record) so the day can see the effect.

## 4. Checks

- Unit: off = identical commands; fixed: a full-turn target 0.234 gives motor 0.234 + h_up, a reversal steps by the
  sum, the ceiling clips at the mechanism end; refusals of D3.
- HIL (the MCU model with a play dead band): one transport with `fixed` at the model's play -- arrival errors against
  off. The core and the real loop are touched: runs29 gate (sim unchanged) and the affected HIL tests.
- Hardware day: row ④ measures the play (both sides, unloaded / loaded); with `fixed`, a few m of M1-M3 arcs at full
  AUTO turn, the gyro-measured curvature against 0.3616.

## 5. Questions for review

Q1. (B) over (A) for this truck, given the cap is software and the mechanism has 0.295 rad of room?
Q2. The legacy odometry pose turns with the motor q: should (B) feed it the wheel-side estimate (q - side x h), or
leave it (the corrected pose is the position estimate; the legacy pose feeds travel judgements only)?
Q3. `fixed` per side from row ④, or one symmetric h until loaded/unloaded and both directions are measured?
