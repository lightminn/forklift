# The real truck's steering play countermeasure (lead 2026-12-12)

Status: plan rev 7, approved by the lead 2026-12-12 ((B), default off; partial use per leg; implementation reviews 1-3 rounds) (Codex plan review 6: (B) conditionally sound, activation on hold until the day's data meet D1; P1 fork-tip rotation in the margin, P1 reading lag and the AUTO range, P2 ④a complete / crossed -- taken in. Review 5: P1 per-side error bound and its coverage in the permit, P1 presteer on ④'s upper bound; P2 ARM split. Review 4: P1 the wheel angle needs both halves verified -> symmetric trial and learn dropped; P2 presteer room, replan conditions, mismatch tolerance. Review 3: P1 asymmetric range, P1 unknown contact -> standing presteer; P2 frames, ④a at_cap. Review 2: P1 unknown contact side; P2 scan check, travel inputs, pocket condition, conditions of use. Review 1: Q1 (B) agreed with conditions; P1 motor / wheel split, stop checks, odometry; P2 off by absence, scope, Q3). Follows `docs/plans/2026-12-10-sim-real-defects.md` 3.1b / 3.4 (the real form
left "a separate decision with 3.1b") and `docs/plans/2026-12-11-play-learner-record-only.md`.

## 1. The question

The simulation lowers the planner and tracker curvature by the play's reach (3.4: `kappa(dmax - h) / kappa(dmax)`,
then the 0.84 margin) because there the steering command limit is the wheel's own end: no command past it exists. On
the real truck the binding limit is a software cap, far inside the mechanism:

- mechanism ends measured +-30.32 deg (0.529 rad, 2026-12-08), steering map +-45 deg (ideal bicycle, unmeasured);
- AUTO capped at `auto_curvature_inv_m` 0.3616 1/m = q 0.2326 rad (the map is a linear table over sampled
  tan(q)/0.66, Codex review 1), 0.2911 with h added;
- play `STEERING_BACKLASH_RAD` 0.117 rad (provisional), half play h 0.0585.

With the play taken up, a motor-side q of 0.2326 leaves the wheels near 0.2326 - h = 0.174 rad: about 0.27 1/m against
the 0.3616 the planner and tracker assume (75 %) -- the same "command on its limit, no margin" that broke the simulated
tours (26811, 26860). Two forms:

| | (A) lower the curvature (the simulation's form) | (B) keep the cap, let the inverse command past it by the half play |
|---|---|---|
| planner / tracker curvature | 0.3616 x tan(0.176)/tan(0.234) = 0.270 1/m | 0.3616 unchanged |
| motor-side q at full turn | 0.2326 | up to 0.2326 + h = 0.2911 (inside 0.529 by 0.238) |
| narrow cases | the 0.84 CPU run (0.1917) lost A-D C, D, B0; 0.75 loses more | unchanged |
| needs the play known | no (a fixed rule from h) | yes -- a wrong h over- or under-steers by the error |
| change to the operating curvature | yes (runs29 + HIL, lead condition 2) | no |

**Recommendation: (B)**, default off, the half play from the hardware day's measurement (row ④) or the 3.1b learner
once its record-only values agree with it -- **on the conditions of section 3** (Codex review 1): the inverse moves
only the motor-side angle sent in DRIVE; every judgement that reads a curvature from the steering (rear wheel speeds,
the speed re-limit, the rear-wheel frame watch, the drive permission's stop arc, the B / C stop bounds, the odometry)
reads the wheel-side estimate instead, and a measured play above `STEERING_BACKLASH_RAD / 2` is refused (the bounds
assume it): (A) or a new bound is then a separate decision. The mechanism's room alone is not the argument.

## 2. Where each value binds today (main 8d754bb3c)

| Value | Defined | Read by | Binds | Under (B) |
|---|---|---|---|---|
| steering map, +-0.7854 rad, ideal bicycle | `vehicle.yaml` `steering_map` | `RealVehicle.steering` (q <-> curvature) | q range; `FW_STEER_MIN/MAX_RAD` (`tools/real_vehicle_header.py`) | unchanged |
| mechanism ends +-0.529 rad (KTH ends at low duty, 2026-12-08) | `vehicle.yaml` comment only | nothing on angle; the firmware's end protection is by progress (duty >= 0.8 with < 0.005 rad in 0.3 s -> hold duty 0.3), not angle | the wheels stop physically | new field `steering_control.mechanism_end_rad` {value 0.529, measured: true}: the inverse's ceiling |
| `command_margin_rad` 0.0031 | `steering_control` | `RealKinematics._command_q` (map ends minus it), firmware DRIVE clip +-(0.7854 - 0.0031); STEER_OUT_OF_RANGE on the *measured* q past the map | a new q target | `_command_q` runs before the inverse (core 8897): D2's clip is applied after it |
| `auto_curvature_inv_m` 0.3616 (q 0.234) | `steering_control` | `auto_command_curvature_range` -> `real_run.planning_settings` (planner, travel, tracker caps), `real_autonomy` assembly check (`curvature_beyond_steering`), `real_loop` safety kappa bound, `tools/bridge_scan.py` | curvature only; q itself is never clamped at 0.234 | the curvature cap stays; the motor q may exceed 0.234 by at most the half play |
| `STEERING_BACKLASH_RAD` 0.117 | `real_vehicle.py` constant | `real_loop` safety bound widening, teleop, corrected odometry play detector, the learner's `max_half_rad` (h/2) | bounds, not commands | unchanged (a bound >= the play); the inverse's own h is a separate measured value, refused if > this / 2 |
| `creep_threshold_rad` 0.05 | `steering_control` | core creep on `target - measured q` | AUTO speed | already reads the compensated target (core 8900 before 8904) |
| `steering_rate_rad_s` 1.0 | `steering_control` | host q slew; premise S1 (the board's own reference slew is 0.5 rad/s) | target step | a side change adds a step of up to 2h, slewed like any other |
| rear wheel speeds | `RealKinematics.finalize` | the slewed q's curvature | wheel speed difference | **would read the motor q**: 0.2911 gives 0.459 1/m of speed difference (+27 %), a held side near straight 0.09 1/m -- must read the wheel side (D2) |
| drive permission stop arc, B / C stop bounds | `real_loop` 5318 / 2122 / 3255, `drive_permission` 880 | the measured motor q (B: with the AUTO ends, widened by 0.02 + 0.117) | the permit and the stop checks | must take the wheel-side estimate and the compensated targets (D2b) |
| scan yaw-rate check 0.3616 | `odom_history` 56 | a scan batch's yaw rate | scan refusal | an odometry turning with the motor q would exceed it; fixed with the odometry (D2c) |
| `steer_play_learn` "off" | `real_autonomy.FEATURES_OFF` | core 8900 (`steer_play_target`), learner made at core 7993 | the inverse | today switching it on fails: the real `drive_geometry` is None (`wheelbase_m`, then `max_steering_rad`); the learner's start h and limit are scalars; the operating IMU source drops the gyro samples |
| odometry pose | `RealOdometry` (motor q x wheel distance); operating AUTO builds it without `CorrectedTurn` | travel judgements, **SLAM's odometry and the fork entry alignment** (real_loop 3165) | -- | turns with the motor q: (B) moves it h further from the wheels -- must turn with the wheel-side estimate (D2c) |

## 3. The default-off option (to fill on the hardware day)

D1. Off by absence (Codex review 1 P2): no new field in today's `vehicle.yaml`, so its hash, the C2 / C13 approvals
and the calibration ID stay as they are (no `measured: false` sub-provenance, which C12 refuses). When the day's
value is entered, `steering_control.play_compensation` is added: `{mode: fixed, half_up_rad, half_down_rad,
mechanism_end_rad: 0.529, provenance: {source: <row ④ / ④a record>, measured: true}}`, and the changed file goes
through the same approvals as any `vehicle.yaml` change. Modes:
- absent: today's behaviour exactly -- the core's `steer_play` stays None.
- `fixed` (the only mode of this plan): the learner with fixed halves (learning off), **each half bounded by
  independent data** (Codex reviews 4-5 P1: a correct sum does not bound each side -- 0.030 / 0.030 for a real
  0.010 / 0.050 is 0.020 off on one side). Per side and condition:
  - the half itself from ④ extended to each contact side (`docs/plans/2026-12-09-steering-backlash-and-yaw.md` ①-2:
    the ruler on the wheel, ~1 mm / 300 mm = 0.0033 rad): the motor q at which the wheel starts moving on that side,
    against the same day's straight zero q0 (③, D435i yaw) -- `half_side = |q_start_side - q0|`, three repeats;
  - its error bound `e_side` = the repeats' spread + the ruler resolution + q0's uncertainty + the reading lag (Codex
    review 6 P1: a person calls the moment the ruler moves, so the same late reading three times does not show in the
    spread -- the lag x the steering rate is added as KTH angle), and the bound checked over the AUTO steering range
    with ⑥'s two-direction drive records (`docs/plans/2026-12-09-steering-backlash-and-yaw.md` ⑥), not only at
    straight;
  - ④a's learned half on that side within `e_side` of it as the cross-check -- both sides `complete`, not `at_cap`, no
    uncrossed or mismatched metres, and the replay with ④ given reading `crossing.verdict = crossed` (Codex review 6
    P2); the value entered is ④'s per-side half.
  The permit covers `e_side` (assembly check, refused otherwise; Codex review 6 P1 -- the rear axle alone is not the
  outline): `dkappa` from the real table's `max_curvature_change` over e, and with R the largest radius of the outline
  from the rear axle (fork tips and the load included), `(s^2 / 2 + R x s) x dkappa` over the whole stop distance s must
  stay within the outline's available margin. For e 0.020 rad and s 0.30 m: 1.4 mm at the axle but 13.3 mm at the fork
  tips 1.29 m ahead -- over today's 10 mm outline margin, so such an e is refused (e must be about 0.015 rad or less at
  that margin and stop distance). The lead's explicit agreement is recorded with the entry.
- `learn` is not part of this plan (it needs the gyro samples in the core and a learned sum checked against ④ before
  it may declare contact; a later plan).

The entry lists the conditions it was verified in (`conditions`, a subset of `[unloaded_forward, unloaded_reverse,
loaded_forward, loaded_reverse]`). **Partial use, per leg** (lead 2026-12-12, replacing the per-run gate of rev 4: a
day may not measure all four; the truck tries rather than refuses). The gate is read at each standing start of a
path segment -- a leg, a cusp, a recovery or replan reverse such as the 8.1 backoff (Codex review 4 P2): every
direction change and load change happens standing -- from that segment's direction and the current load:
- listed: the option is on for the segment (inverse, wheel-side estimate for wheel speeds / permit / B bound, the
  wheel-side pose increments);
- not listed: today's behaviour for the segment (motor target = steering target, motor q everywhere), a
  `play_compensation_off` warning once per condition per run, and the run goes on.
Switching only while standing keeps the poses continuous: the odometry integrates increments, and with no travel the
increment is zero whichever angle drives it. After an off segment the contact side counts as unknown (the halves are
not verified in that condition), so an on segment after it starts with the standing presteer of D2b.

D2. Motor side and wheel side split (Codex review 1 P1).
- a. The inverse changes only the steering target sent in DRIVE: `q_motor = q_target + side x h_side`, clipped
  after `_command_q` at `min(q_auto + h_side, mechanism_end_rad - command_margin_rad, map end - command_margin_rad)`,
  `q_auto` the table angle of `auto_command_curvature_range` (0.2326). The learner gets per-side halves and per-side
  limits (today scalar), and its geometry from the real vehicle, not `drive_geometry`.
- b. A wheel-side estimate `q_wheel` from the measured motor q's history through the play (the learner's own wheel
  model: the wheel stays put until the motor has crossed the play, `steering_play.py` 84 -- not `q - side x h` at the
  reversal instant), updated on every valid STATE. **Contact side unknown** (Codex review 2 P1) at the start, after a
  reboot, a STATE gap or a lost KTH sample (the corrected odometry's play detector rule): the wheel may be anywhere in
  `[q - h_up, q + h_down]` (pushed up, the wheel trails h_up below; Codex review 3 P1). Three arcs cannot cover the
  curvatures between them (review 3 P1), so the truck does not translate while the side is unknown: a standing
  presteer turns the motor one full play at its upper bound (Codex review 5 P1: ④'s largest repeat plus its
  measurement error, never a learned sum; refused above the 0.117 rad the bounds assume)
  in one direction on continuous valid KTH readings, which fixes the contact side; the direction is the one with room
  for it inside the mechanism ends minus the margin, toward the centre when both have room (Codex review 4 P2: near
  the cap there is no room toward the target); then the target is approached with the wheel model following, and
  driving resumes. After a STATE gap while driving, the existing break handling stops the truck and its standstill is
  confirmed on the encoders before this presteer. The B
  bound widens over the whole range while unknown. `RealKinematics.finalize`, the speed re-limit and the rear-wheel frame watch take its curvature
  for the wheel speeds; the drive permission's stop arc takes `q_wheel`; the B stop bound widens over the measured q,
  `q_wheel`, and the compensated AUTO ends (`q_auto + h`) by the response and the backlash as now; C keeps the sent
  targets (already in it).
- c. The odometry: two poses under the option (Codex review 2 P2). The existing `RealOdometry` pose (motor q) stays
  the input of every travel judgement as now -- the SLAM hold's `odom_from_base` XY travel, the first-DRIVE watch's
  yaw, D5, stand-still. A second pose turning with `q_wheel`'s curvature (same wheel distance) is the one frame of
  every position estimate (Codex review 3 P2): SLAM's scan placement / odometry prior, the pallet observation's
  `face_odom` (recognition worker 192), the B -> C handoff and the fork entry alignment -- never mixed with the
  motor-q pose in one comparison. The scan yaw-rate check (`odom_history` 53: the encoder speed
  difference and the raw KTH widened) keeps its bound; a test checks scans are accepted at the compensated full turn.
  Absent option: one pose, the motor q, as today.

D3. Refusals before ARM (Codex review 5 P2): an entry that is present but incomplete refuses ARM -- the evidence
missing (④ per-side halves, `e_side`, the ④a cross-check, the lead's record) or any of the values below; a valid entry
whose mission needs a condition outside its list runs with the option off (D1), never refused. The values: a half missing, negative or above `STEERING_BACKLASH_RAD / 2`, provenance not measured,
`q_auto + h` above `mechanism_end_rad - margin`, the ④a / ④ agreement or the lead's record missing.
Since 2026-12-17 (lead): a day the play could not be measured enters 0.045 rad from 12-08's look as `provenance.measured: false` with
`cross_check: null` (`tools/play_compensation_entry.py --unmeasured`), one half both ways, the full play 0.117 and an error bound that holds
no play at all. The operating run warns it (C12, `NOMINAL_WARN`) and goes on. D1's outline margin does not refuse it: the permit's outline
envelope is widened to what that error may move the outline over the stop distance instead (29.6 mm at the 0.15 m/s cap for 0.045, the
file's is 10 mm), so the obstacle check covers where the truck may really go (Codex 2026-12-17 P1). With no entry at all nothing is
widened, as before: the bare play's 0.0585 would be 37.6 mm by the same formula. The bound takes the play as no more than 0.0585 each way, as
the parser's cap on a measured half does; 12-08 saw only the whole 0.117 (Codex: 0.100 / 0.017 would be past it). A wider envelope can also
stop the truck beside an unknown or occupied cell 25 mm off its side, docking and withdrawing included: meant, and looked for in the
confirmation run.

The confirmation on the MCU model, once each, the bundled pallet by its 45.5 cm face (45 mm of room a side; no camera, no contact):

| Run | The model's play / the entry | Fork side error at the lift | Put down off by | Return's end |
|---|---|---|---|---|
| 29774, a whole day | +-0.0585 rad / 0.045 unmeasured | 0.7 mm, 0.21 deg (least fork-block gap 41 mm) | 30 mm, 0.57 deg | 1.3 cm, 1.7 deg |
| 29775, the operating half | none / 0.045 unmeasured | 0.7 mm, 0.06 deg (40 mm) | 58 mm, 1.8 deg | 1.0 cm, 1.5 deg |

The wider envelope did not make it stand longer: 78 s and 61 s of `hold:unknown` on the return and 27 s and 23 s on the carry, against
149 s and 79 s, and 27 s and 7 s, in 29709 and 29710 with 10 mm. In 29775 the truck's own heading was 1.85 deg off at the end of the
carry (position 18 mm), which is most of its put-down error; its odometry takes off a play that truck does not have.
In the HIL run 29777 the model board's process stood still for about 60 ms (20:51:07), took three
commands written in time at once and revoked the permit; that test was run again.

D4. Scope: AUTO path following only -- `STEER_PLAY_PHASES` minus every tick where the pocket check is active (the
core's own `pocket_phase` condition, core 2899: it starts up to 0.20 m before the docking straight on a known pallet,
core 2684), never near tracking, holds or teleop. The planner and tracker curvature do not change.
Since 2026-12-17 the approach's docking straight and the insert are in it when the insert follows the SLAM to its end
(`docking_follows_slam()`, [why](2026-12-17-insert-follow-slam.md)); in the insert no standing presteer, and a contact side not known is
warned (`play_side_unknown`) and driven on with the bare target.

D5. Records: the mode and halves, `q_motor` / `q_wheel` per tick, the clipped ticks, and per AUTO arc the commanded
against the gyro-measured curvature (the 3.1b record).

## 4. Checks

- Unit: absent option = identical DRIVE, wheel speeds, permit, odometry; unknown contact side: no inverse, the permit
  presteer standing through one full play before any translation, the range `[q - h_up, q + h_down]` asymmetric; a condition outside `conditions`: no inverse; the travel
  judgements read the motor-q pose with the option on; scans accepted at the compensated full turn; `fixed`: a full-turn target gives q_motor
  0.2326 + h_up with wheel speeds at 0.3616, a reversal's q_wheel holds until the motor crosses the play, the clip at
  the mechanism end; refusals of D3.
- HIL with the MCU model's play dead band: a transport with `fixed` at the model's play against absent -- arrival and
  the pose against the model's wheel-side truth (the default HIL's LiDAR and SLAM share the odometry pose, so an
  independent wheel-side pose is recorded from the model). Core and real loop touched: runs29 (sim unchanged) and the
  affected HIL tests.
- Hardware day: ④ / ④a give the play; the effect needs AUTO arcs (the M1-M3 profiles are TELEOP and do not run the
  inverse): a short AUTO arc pair at full turn with the gyro-measured curvature against 0.3616, absent vs `fixed`.

## 4b. Hardware-day cost (lead 2026-12-12: can one day measure it?)

Against the order sheet `docs/plans/2026-12-09-truck-day-order-sheet.md` (hands-on minutes, one person driving, one
reading):

| need | row | already on the sheet | added by this plan |
|---|---|---|---|
| straight zero q0 | ⑥ (field sheet B, D435i yaw) | 40 min | 0 |
| per-side halves + reading lag | ④ play, 3 repeats | 20 min (whole ④) | about 10 min: KTH q noted at each side's ruler start (from the bridge record), slow stick so the lag term stays small |
| ④a cross-check, unloaded forward | ④a | about 10 min | 0 |
| ④a unloaded reverse | ④a again (`HW_PART=playr`) | -- | about 10 min |
| loaded forward + reverse | ④ (one repeat set) + ④a loaded | -- | about 25 min (pallet on the forks, both directions) |
| outline margin check, e bound | offline (Claude) | -- | 0 on the day |
| effect check: AUTO arc pair, absent vs fixed | new, after the PR is on the Jetson | -- | about 10 min (optional) |

The unloaded forward condition costs about 10 min over the sheet; all four conditions about 45-55 min, which the
sheet's day (gyro warm-up, firmware, survey, operating runs) probably cannot spare. So the expected first day is
partial: unloaded forward on (and unloaded reverse if time allows), loaded off with the warning. If the e bound fails
the outline margin (e above about 0.015 rad) the option stays off that day, with the record kept for the next.

## 5. Questions for review

Q1. (B) over (A) for this truck, given the cap is software and the mechanism has 0.295 rad of room?
Q2. (answered, Codex review 1) The operating odometry feeds SLAM and the entry alignment: it turns with the
wheel-side estimate from the motor history through the play (D2c).
Q3. (answered, review 4) Per side, both halves verified against ④ within 0.010 rad with the lead's agreement; no symmetric trial (D1).

## 6. Implementation PRs

- PR-1a (this file's first PR): `plant/real_play.py` (the entry's parser with the D3 refusals, `play_for_vehicle`,
  `RealPlayModel`: the wheel estimate from the measured motor q, the contact side, the inverse with its per-side
  ceiling, the command side's wheel, the per-segment gate), `RealKinematics.play` (the wheel speeds on the command
  side's wheel while on with the contact known), the core's inverse in the command assembly (path following outside
  the pocket check, `MissionCore.pocket_phase_active` shared with the permission tick) and the gate at standing
  starts with one `play_compensation_off` warning per condition. Inert: `vehicle.yaml` still refuses the field, and
  nothing sets `RealKinematics.play`.
- PR-1b: the wheel side's readers in the real loop. **One pose, not two** (a deviation from D2c, for review): under
  the option `odometry_step` feeds every STATE to the model (a missing steering or a broken step: contact unknown)
  and integrates the wheel estimate's angle while on with the contact known, so every reader of `odom_pose` --
  the SLAM history, the tracking pose, the pallet observation, the B -> C handoff, the entry alignment, and also the
  travel and standstill watches -- reads the same frame and no comparison can mix two. The travel watches' distances
  are the same wheel counts; only their heading follows the wheels, the physically truer one, and only while on.
  The drive permission's arc and a hold's braking read `RealKinematics.held_wheel_curvature`; B and C are unchanged
  (they widen q by the backlash, which covers the wheel range, test `test_the_b_and_c_stop_bounds_cover_the_wheel_range`);
  the confirmed-frame watch reads the booked curvature, already the wheel side's. The scan yaw bound is unchanged
  and accepts the compensated full turn (test). The real loop's `play_standing` (no motion frame outstanding, the
  encoders still) and `MissionCore.real_play_gate`, asked before the tick's permission; a request for another
  direction or load than the gate holds waits at zero wheel speed until the standstill is confirmed (Codex PR-1b r1).
  The model is fed once per STATE, on the STATE path only. The one-pose choice changes the SLAM hold's travel (it sums
  `base_link`'s XY, 0.34 m ahead of the axle, whose heading now follows the wheels): Codex's synthetic case gave 1.5017
  m (motor pose) against 1.4972 m (wheel pose) around the 1.5 m hold limit. Accepted (rule input, not a measured
  physical value -- the change policy's own call): the hold limit bounds dead-reckoning growth, and the wheel-side
  travel is the truer one; the difference (0.3 %) is the motor pose's own error, and it exists only while on.
- PR-2a: the vehicle file takes `steering_control.play_compensation` (read through the same parser; an incomplete
  entry refuses the file, so no run is assembled and nothing is armed; host only, the calibration ID unchanged) and
  `RealKinematics` builds the model from it; the standing presteer (`RealPlayModel.presteer_target`, the core zeroes
  the wheels and turns the motor one full play upper bound plus two side bands toward the centre, or the way with room,
  until the contact side is known; one `play_presteer` warning per start; never on a hold or outside path following;
  then, standing, the wheel is brought inside the AUTO angles -- the target 20 mrad inside them -- before any drive,
  and while driving a wheel past them by more than a 5 mrad band settles in again; Codex PR-2a r1-r3);
  the run's assembly widens the permit's outline by an entry whose `e` breaks the margin (`play_outline_envelope`; a measured one was refused until 2026-12-25: the steering map's
  steepest change over e, the permit's stop distance at the S10 speed cap, the largest outline radius of the unloaded
  and loaded footprints, against the permit's envelope; each side's e plus the 5 mrad band the wheel may pass the cap by after settling in, so e about 0.010 rad passes at today's values) and records the
  entry; `tools/play_compensation_entry.py` turns rows 4 / 4a into the entry (only clean conditions whose learned halves
  lie within row 4's e; the rest stay off, warned), and the order sheet's rows 4 / 4a say what to note for it.
- PR-2b: the HIL transport `fixed` against absent. The MCU model has no play and the HIL LiDAR is cast from the loop's
  own odometry pose, so this needs a dead band in the model's steering plant (KTH on the motor side) and a wheel-side
  truth pose it records; then a transport each way. Done (lead 2026-12-12: minimal, one or two runs): the model's
  plant takes `--steer-play UP:DOWN[:W0]` (KTH on the motor, the wheel within [motor - UP, motor + DOWN]), the runner's
  `--hil-steer-play` passes it and casts the LiDAR and the carried pallet from the wheel-side truth (the dead band
  mirrored on each STATE, its own odometry; the end row's `hil_wheel_truth` is the gap to the loop's pose).
  `tests/integration/test_real_run_hil_play.py`, the full transport with play 0.04 / 0.03 rad, ws1 2026-12-12, two
  pairs: absent -- the loop parted from the truth by up to 0.26 m / 0.25 rad (its 900 s deadline before done) and
  0.47 m / 0.27 rad (done, the pose 0.20 m off at the end); `fixed` with the matching entry -- `mission_done` both
  times, gap below 1e-6. A third pair: both stopped in return_home at (1.89, 0.33, 0.21) until the deadline -- the
  HIL transport's own stall by the obstacle at (2.6, 1.4) (`docs/plans/2026-12-11-real-blocked-escape.md` section 1,
  with no play), so the test asks the compensated run for every turning leg driven, then done or that stall; gaps
  0.47 m / 0.27 rad absent, below 1e-6 fixed. The mirrored wheel stayed within 0.8 mrad of the plant's on every STATE. The compensated gap is that small because the
  entry's halves are the plant's exactly and the mirror is the same clamp: this checks the wiring and the closed loop,
  not a wrong entry (the e bound and the outline check carry that). S10-A alone does not show it: its approach is the
  pocket phase, where the compensation stays off.
  2026-12-17: the two runs are two tests in two files (`test_real_run_hil_play.py` fixed, `..._play_absent.py`), each
  on its own side of a fixed bound (0.02 rad / 0.01 m absent, 0.01 rad / 0.01 m fixed, which together imply the
  comparison), and their own deadline is 600 s: one test held both, 790-831 s when both completed and 1346 s when one
  waited out its 900 s in return_home.
