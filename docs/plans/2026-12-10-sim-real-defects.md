# Real-truck defects in the Isaac runner and a survey that survives them

Lead request 2026-12-10 (user: "유격·헛돎 넣어서 다시 돌려봐. 이게 성공하도록 자율주행을 강건하게 짜는 게 진짜 중요한 문제").
The 2026-12-10 hall survey (ws1 `test_runs/survey_1209a`, job 26641, snapshot `console_0779320d`, SEED 98,
`tour_s98.npz`, GYRO measured v5_prelim_c, team_spec_quantized) completed 378 m with map nodes within 6.7 cm and
0.36° of the truth, but its plant had only datasheet-level errors: rigid tyres, no steering play, a constant 2 cm
LiDAR noise and an exact wheel radius. The real truck has about 0.117 rad of steering play (provisional; the KTH sits
on the motor side, so the sensor does not see the wheel angle) and visible wheel spin. The PR-1 fault models
(`forklift_core.localization.odom_faults`) only replay recorded runs; the runner has no way to put them in.

## 1. Runner options (stage 1; default off, every operating default unchanged)

Each is recorded in `meta.json` `plant_defects` (option values, the event list); off, the record and the run are as
before. They are simulated estimates, not truck measurements.

1. `--steer-backlash-rad B` -- **plant-side play** (`IsaacPlant`). The steering command is the motor side `m` (the MCU
   closes its loop on the KTH). Each front steering joint's target is the wheel side `w`, which follows `m` only once
   the play is taken up: `w = clip(w, m - B/2, m + B/2)` (`w` starts at the first `m`). The plant's steering
   measurement (`IsaacPlant.sample().steering`, which the core reads as the actual steering) and the encoder model's
   steering input are the motor side: the joint angle `+ (m - w)`. The truth (`slam_log.steering_rad`) stays the
   joints'. The live console's measured steering (`live.publish` `steering_rad`, which the tour driver reads for each
   leg's start and steering timeout) is the motor side too; records that dump the joints stay the truth. The reading
   `q + (m - w)` also carries the joint's own tracking error `q - w`, as a motor-side sensor would carry the motor's.
   Value for the run: 0.117 rad (`real_vehicle.STEERING_BACKLASH_RAD`, provisional). Per joint, not the
   truck's one motor and linkage -- an approximation. Paths that set the steering joints without `IsaacPlant.steer`
   (the relocalization observe move, the probes) do not see the play; the survey uses none of them.
2. `--wheel-slip-seed S` -- **counted wheel spin** (encoder side). A causal version of PR-1's event table with its
   kinds, lengths and ratios: `start_spin` (0.4 s, both wheels, 1.0 x plus 3 rad/s the way the command goes),
   `sustained` (2.0 s, both, 1.3 x), `one_wheel` (1.5 s, left, 1.3 x), `lock` (0.8 s, both, 0.5 x). The next event
   may start `EVENT_SPACING_S` 20 s after the last one ended; from then on, at each tick, the kinds whose condition
   holds are eligible and the least-used of them is taken (ties drawn from the seeded generator), so the moving kinds
   do not take every start and stop: standing (true rear speed < 0.02 m/s) with a nonzero
   applied command for `start_spin`, moving (> 0.05 m/s) for `sustained` / `one_wheel`, braking (> 0.10 m/s and the
   applied command under half of it) for `lock`. Inside an event a listed wheel's counted increment is
   `ratio x` the true one `+ extra x dt`; the counts never come back. The truth and the plant are untouched (the truck
   does not move differently; the odometry reads more or less rotation). PR-1 has no steering-dependent ratio, so none
   is added. Unlike PR-1 (at most one of each kind per record) events repeat for the whole run -- the truck slips
   visibly -- so the run reports how many of each kind fired.
3. `--wheel-radius-error E` -- the counted rotation `x (1 + E)`: with E = 0.01 the odometry reads 1 % more distance
   than the truck travels (its rolling radius 1 % under the model's 0.125 m). The drive command's 1 % speed difference
   is not modelled. `--odometry-wheel-radius-m` is not used for this: the layer's age table records the geometric
   radius and refuses another.
4. **LiDAR datasheet error**: `--slam-noise-spec` is refused with the shared SLAM / obstacle scan the survey uses. The
   layer's own P3a range noise (`range_noise.model: a2_spec`: sigma = acc / 2 cut at max(0.02, 1.5 acc), acc = 1 / 2 /
   2.5 % of the range up to 3 / 5 / beyond m) draws the one shared scan's noise and gives the grid the same bound. A
   gyro-arm layer copy `config/obstacle_layer_single_team_spec_gyro_v5_prelim_c_a2.yaml` adds only that block
   (`GYRO_LAYER` selects it; the age table is the same file).

Slip and radius error need a team-spec `--encoder-model` and `--record-slam` (refused otherwise). The new code lives
in `forklift_core/plant/sim_defects.py` (pure, CPU-tested); the runner only wires it.

## 2. First run (stage 2)

The same survey with all four on, from a snapshot of this branch: `slam_survey.sbatch`, SEED 98, the same TOUR and
REFERENCE_RUN (and the baseline's TOUR_CONFIG, scene, URDF, MAP_PARAMS, FACTOR, layer budget), GYRO measured with
`GYRO_MODEL=config/gyro_model_d435i_v5_prelim_c.yaml` set explicitly (unset, the launcher takes the 10-23 model and the
age table refuses it) and `GYRO_LAYER` the a2 copy, `EXTRA_ARGS="--steer-backlash-rad 0.117
--wheel-slip-seed 98 --wheel-radius-error 0.01"`. A measurement job: alone on ws1, reserved as the baseline used.
Read: completion, tracking failures, replans, `survey_report.json` world node error against its 0.1 m / 0.03 rad
limits, coverage. The survey's `moving.ok` needs a rigid run of the same script (a TOUR exports no scene), so the
combined verdict is not compared, only these raw numbers. The layer's age table is the defect-free one (the
permission's odometry error bound is smaller than a slip makes: 1.3 x for 0.3 s at 0.3 m/s is 27 mm against the
table's 6.58 mm), so the run is a stress test of the current stack, margins included. If it breaks, one run per defect only as needed to name the cause. The first result goes to the
lead before any fix.

## 3. Robustness (stage 3, separate PRs)

Fix what breaks (follower, replanning, SLAM settings) so the defect run succeeds. Those change operating behaviour:
runs29 and the HIL rules apply, and the defect survey is rerun on the final tree.

### 3.0 What broke (26686, 2026-12-10)

All four defects on, the baseline's tour (SEED 98, tour_s98): replan_failed `leg0:invalid_start` at 47 m after 8
tracker failures (7 cross_track, 1 endpoint_heading; baseline 378 m, 2). The SLAM held (nodes against the truth at most
5.2 cm and 0.37 deg, the baseline 6.7 cm and 0.36 deg), the pacing too (real-time factor 0.383 against 0.379, tick gap
p99 37 against 39 ms, while another user's Isaac training shared GPU 0). Cusps were released 0.35-0.45 m and 0.17-0.43
rad off (baseline 0.14 m, 0.01 rad): the follower cannot hold the path.

A CPU check (simulate_tour's bicycle, the wheel side clipped to within B/2 of the motor side, the turn from the wheel
side, the steering reported from the motor side) reproduces it: B 0 arrives (330 m), 0.08 fails at 24.5 m, 0.117 and
0.15 at the first cusp (4.2 m). Half the play (0.0585 rad) is 22 % of the 0.262 rad steering range; through the 0.66 m
wheelbase it is a curvature error up to 0.09 1/m against the 0.36 limit. Two Isaac split runs (play alone; slip,
radius and A2 alone) confirm which defect breaks it before the fix is judged.

### 3.1 Fix: a steering play inverse with the play learned from the measured turn (core option `steer_play_learn`)

Off by default. The target is the real truck; this PR builds the learner and its simulation wiring, the next PR its
real input (3.1b) -- not after the gyro odometry (실차-지도 PR-2b, on hold). Not a fixed backlash inverse (the play is provisional and drifts with wear, lead 2026-12-10), and not an
integrated curvature trim (Codex fix round 2 P1: one integrated value cannot follow which side the play is taken up
on; a trim kept through a steering reversal doubled the wheel error, +0.18 against +0.09 1/m untrimmed, and the CPU
tour failed at its first cusp with it).

- Model (`forklift_core/control/steering_play.py`, pure): a learned play per side, `half_up` (the motor pushing the
  wheel up, the wheel trailing below it) and `half_down`, both starting at the configured provisional half-play (a
  fixed inverse until the turn says otherwise) and bounded by it (`real_vehicle.STEERING_BACKLASH_RAD / 2` = 0.0585 rad; a bound only: a larger true play is
  under-compensated, the safe side). Per side because the real steering table is an unmeasured ideal-bicycle one: a
  zero offset shows as unequal sides and is absorbed while each side's need stays under the cap (Codex fix round 4
  P2: at B 0.117 a +0.01 rad offset needs 0.0685 on one side, cut at 0.0585 -- under-compensated, the safe side;
  the steering-table measurement S4 stays the fix). The modelled wheel side is `w = clip(w,
  m - half_up, m + half_down)` from the measured motor side `m` (the mean of the two joints; one offset for both).
- Command: for the steering target `d` (the Ackermann target, mean of the two) the side becomes up when `d > w`,
  down when `d < w` (unchanged inside 1e-4 rad, and the motor target is `d + half_up` or `d - half_down` per joint;
  the slew and the creep act on that target. A target cut at the steering limit is marked and not learned from.
- Learning input, source-agnostic: per step the signed travel `ds` (the rear encoders') and the heading change `dyaw`
  over the same interval from a source that sees the wheels, never the measured steering. Simulation: the odometry
  pose with `--odometry-heading gyro` (its heading the gyro's once the bias is found), refused without it.
- Learning: over the last 0.1 m of travel in one direction with every sample pushed from the same side and inside the
  limit (the window cleared otherwise), the wheel side read as `atan(wheelbase * sum dyaw / sum ds)`, the gap `max(0,
  (m_avg - wheel) * side)` (0 when the motor is not ahead: what brings a value learned too high back down), `half +=
  0.5 /m * (gap - half) * |ds|` (the play drifts over weeks; a wheel spin reads the wheel at 0 and the motor's whole
  lead as play, feeding back through the lead -- Codex fix rounds 4-5 P1: at 10 /m a 0.75 m spin on 0.03 1/m ran it
  to the cap, also inside a side's first metre when only that metre was fast; at 0.5 /m it moves at most about
  0.007 rad wherever it falls). Only near straight -- the window's asked angle `|d_avg| <= 0.05 rad`, the read wheel
  within 0.05 rad plus the bound (a verified start may lead the wheel past the asked angle until it is learned down,
  Codex fix round 6 P1) (`|wheel| <= 0.05 rad`): a distance scale error scales the measured
  curvature, a small angle near straight (Codex fix round 3 P1: no play, 1.3 x travel on a 0.28 1/m curve taught
  0.030 rad; gated, nothing, and about 0.014 rad at most near straight). Nothing learns in the first 0.2 m after a
  standstill or a direction change (inside the settle too, Codex fix round 4 P2), the window cleared there. A tick
  the inverse does not command (a hold, the pocket phases, the near tracker) moves the wheel model with the motor and
  breaks the window; the tick's last call counts (the assembly, then a TELEOP target: commanded). Kept across
  missions (the truck's own play), reset with the run.
- Start (Codex fix round 8 P1, lead agreed 2026-12-10): each side starts at **0**, or at a value verified before
  (learned on an earlier run or session, `start_half_rad`, its source recorded) -- never the provisional configured
  play. Started there a truck with less play is overdriven, and at a saturated target (0.3 1/m asked on a play-free
  truck: 0.389 1/m after 5 m) never learns it down; started at 0 the value only rises from near-straight readings, and
  under-compensating is the safe side. Rounds 6-7 lowered the value off straight on steady windows instead; dropped:
  an over-counted distance reads the gap short on the down-pushing side too (Codex round 8 P2: B 0.117, 0.0585 cut to
  0.0506 in 2 s). The first metres without a value are covered by a warm-up, not by a start value: the survey tour
  begins with `--tour-play-warmup-m` (`PLAY_WARMUP_M` on `slam_survey.sbatch`; `tools/survey_tour.py` `PlayWarmup`):
  forward / back passes of 1.5 m at a 0.06 1/m curvature flipped every 0.5 m, in whole round trips (12 m for the survey, below); the tour
  starts only once the passes are driven, the truck stands and is back within 0.4 m / 0.2 rad of the start, else the
  probe ends `play_warmup_failed` and the survey fails (Codex fix round 9 P2); on the truck the
  operator's teleop to M1-M3 does the same (learning there, 3.1b). CPU tour (`--warm` 6 or 12 m, start 0, seeds 0-1):
  B 0 / 0.08 / 0.117 / 0.13 all arrive, B 0.117 learning 0.0555-0.0562 against 0.0585; without the warm-up B 0.117 and
  0.13 fail 4.2 m in.
- Applied: AUTO ticks of observe / approach / transport / return_home (`assemble_command`) and the simulation's TELEOP
  branch (the survey tour, `core.steer_play_target`); not while the near tracker runs, not in insert / lift / extract
  / lower / withdraw, not while a scene escape or a scene replan (its standing presteer settles on the nominal angle)
  runs, not on a TELEOP straight reverse (it checks the measured steering against 0) -- Codex rounds 2 and 5. A hold
  keeps the steering command as it is. The TELEOP creep reads its steering error against the target the inverse sends
  (a preview; like the nominal target it uses the drive's curvature from the tick before -- a one-tick lag the nominal
  path already has, not closed here). Refused with `--record-boundary`, as are the plant defects of 1 and 3.3 (the
  replay does not run the physics step their state and the learner move in).
  Runner: `--steer-play-learn on` (needs `--odometry-heading gyro`) feeds the odometry pose step before each tick and
  records the learned play (meta `steer_play`); the real truck's `FEATURES_OFF` keeps it off.
- Permit: the play already puts the wheel side anywhere within the half-play of the motor side, which the permit (it
  reads the motor-side steering and the nominal curvature) does not see today. The inverse moves the wheel side to
  the nominal target (within `true - h`), so the path it checks is driven more closely; it does not widen what the
  permit misses. Widening the permit by the learned play is a follow-up if Isaac shows a stop-distance case.
- CPU check (`simulate_tour`'s chain with the play, the 0.262 rad steering limit, the gyro heading with per-tick
  noise and bias, the encoder distance 1.01 x with 1.3 x for 2 s in every 20 s; the D435i's measured noise density
  0.0118 deg/s/rtHz is about 0.0016 rad/s per 120 Hz tick): with noise 0.005 rad/s and bias 0.001 rad/s, seeds 0-1,
  B 0 / 0.08 / 0.117 / 0.13 all arrive at 330 m, learned (up, down) about (0.001, 0.002) / (0.039, 0.039) / (0.055,
  0.056) / (0.053, 0.055) against true 0 / 0.04 / 0.0585 / 0.065 (capped 0.0585); at a 12x noise (0.02, bias 0.002),
  seeds 0-2, all four arrive too (rerun after the round-6 gate and band: the same, learned values within 0.006;
  after round 7's off-straight lowering, seeds 0-1 at both noises: all arrive, B 0.08 / 0.117 / 0.13 learning about
  0.027 / 0.044 / 0.049). From 0 with a fast start (10 /m) the 12x noise failed B 0.13 on two seeds; a median
  of window readings failed B 0.117 at the first cusp (the second side learned too late). Open loop the provisional
  start overdrives a play-free wheel past the near-straight gate; in the tour the follower steers it back and the
  value comes down. Without the inverse B 0.08 fails at 24.5 m, 0.117 and above at
  the first cusp. The CPU model is an illustration (no joint dynamics, no front/rear wheel speed mismatch): Isaac
  decides.
- Isaac b117all (ws1 26783, 2026-12-10, 6 m warm-up, gain 0.5, side band 1e-4): `replan_failed` at 56 m, learned
  0.030 / 0.027 against 0.0585 from only 2.1 / 3.4 m of learning. The measured motor side moves with the steering
  joint's error under load (the real KTH counts 1.5 mrad), far over the 1e-4 band: the wheel model clamped to it passed
  an unchanged target, the side reversed mid-leg (the motor swung across the play: -0.056 to -0.023 at a held -0.040)
  and every reversal cleared the window. The tour itself is mostly curved (12 % of the first 400 s near straight even
  without defects, 61 % saturated with this play), so the warm-up has to deliver the value. Fixed: side band
  `SIDE_EPS_RAD = 0.005` (above the reading's noise and a few counts; a held target's wheel may sit that far before the
  motor reverses), gain 1.0 /m, the survey warm-up 12 m (`PLAY_WARMUP_M=12`; the probe's wall limit now 40 s a metre,
  at least 240 s). CPU with a KTH-counted noisy motor reading and the heading's noise, 5 seeds, 12 m warm-up: B 0 /
  0.08 / 0.117 / 0.15 learn at most 0.0017 / 0.0375-0.0405 / 0.0549-0.0568 / 0.0574 (cap 0.0585); at gain 0.5 the
  same 12 m reached about 85 %, and the band 1e-4 left the value near 0 (the test that pins it).
- Codex round 10 (06f56679d): P1 at 1.0 /m a spin or a 1.3 x over-count mid-tour reads the wheel straight and the gap
  as the whole motor angle (a play-free truck to 28.7 mrad, past the 0.36 1/m curvature) -- each side now learns for
  `LEARN_M = 4` m of accepted windows (98 % at 1.0 /m) and then holds; P2 the 5 mrad band kept the first side from
  being taken off a TELEOP ramp (2.75 mrad a tick) and nothing was learned -- the band now guards only a reversal.
  CPU (ramped target, KTH counts, heading noise, 5 seeds, 12 m warm-up, then a 1.5 s spin at 0.5 m/s): B 0 / 0.08 /
  0.117 / 0.15 learn at most 0.0017 / 0.0383-0.0405 / 0.0558-0.0566 / 0.0573 and the spin moves nothing. Left open:
  a side short of its 4 m after the warm-up (B 0's down side 2.6-3.6 m) keeps learning in the tour, where a spin can
  still pull it by at most what its remaining metres allow.
- Codex round 11 (f5e28a74a, the PR's last review round, lead 2026-12-10): P1 that open side -- a 1.5 s spin filled a
  play-free down side's last 0.44 m and held 18.3 mrad (0.376 1/m for 0.35 asked). Learning now ends after
  `LEARN_TRAVEL_M = 13` m of counted travel (the 12 m warm-up and its return; on the truck the teleop's first metres):
  a short side keeps what it has, nothing is learned in the tour. A spin inside the warm-up is still read; later
  warm-up windows pull it back at 1.0 /m. From here the Isaac results decide (lead).

### 3.1b The real truck's learning input (next PR)

As built (2026-12-11): record only, offline over the teleop and IMU records -- `docs/plans/2026-12-11-play-learner-record-only.md` (the live wiring below waits for the day's values to agree).

The real odometry pose (`real_vehicle`) integrates the measured motor-side steering, so it cannot teach the learner.
What the truck has today:

- (a) The D435i gyro. The owner process already opens the gyro stream at 200 Hz with the accelerometer
  (`tools/d435i_owner.py`, `tools/depth_device.py`), and `ImuSource.push` counts and drops its samples (only the
  accelerometer feeds the tilt watch). Keep the yaw-rate samples and integrate them with `RealGyroYaw`
  (`forklift_core/localization/real_gyro_yaw.py`: the axis, the standstill bias, the integration over the encoders'
  own acquisition intervals, the window cleared on a broken axis or sample gap) into `dyaw` -- a learning input only,
  not mixed into the odometry (Codex fix round 3 P2).
- (b) The SLAM map heading, one pose per scan: a curvature bound cannot drop its small correction jumps (0.5 deg over
  0.2 m reads 0.044 1/m); not an automatic input until a scan-time match check is validated (Codex fix round 3 P2).

(a) only; with the IMU unqualified the inverse stays off (it learns nothing and adds nothing). The real steering
table is the unmeasured ideal-bicycle one: per-side learning absorbs a zero offset, a link-ratio error is small near
straight where it learns; the steering-table measurement (S4) stays the real fix. The real
loop feeds the learner in the same place as the simulation (before the command assembly), AUTO path-following ticks
only, with the same exclusions.

**Record-only first (lead 2026-12-10).** The 3.1b PR adds a record-only mode before the inverse can act on the real
truck: the learner runs on the gyro input, the inverse is not applied, and the learned value per side and the
measured curvature are recorded. Truck day (order sheet row ④a): the first 10-15 m of teleop with the record-only
mode on, and the same day's floor play measurement (row ④) compared with the learned value. If the learned value is
far from the measured one, or differs by load or by direction beyond the per-side split, the inverse is not turned on.

Out of scope, recorded: a play of 0.15 rad fails even with the inverse -- its worst-side reach (0.29 1/m) is under
the planner's 0.36 limit; the planner's curvature limit would have to come down (lead 2026-12-10: record only).

### 3.6 Simulation against the real truck (lead 2026-12-10, the user's question)

The defect models here (a play dead band, a spin table, a radius factor) are simplifications; the real truck's will
differ. What that does and does not affect:
- In its favour: the learner is not trained on simulation data. It learns on the real truck from the truck's own
  sensors at the start (the warm-up), so the simulation tests the mechanism, not the value.
- Assumptions that may not hold on the real truck:
  - the play is symmetric and constant (the learner splits it per side, but assumes each side stays put);
  - it does not change with elasticity, friction or load (a loaded truck may twist the linkage more);
  - the real gyro's noise and bias, and the KTH7801 counts' resolution, are not the simulation's;
  - the floor's spin pattern (where and how often the wheels spin, how much) is not the seeded table's.
- How the real truck checks them: the 3.1b record-only mode (above) against the floor play measurement on the same
  day, unloaded and loaded, both directions; the steering-yaw field sheet (row ⑥) for the turn the steering gives;
  the spin rows of that sheet (`HW_PART=spin`) for the spin pattern; S8 for the radius. The inverse stays off on the
  real truck until the learned values agree with the measurement.

### 3.4 The curvature limit leaves the steering play's reach (lead 2026-12-10)

What 26811 showed (learner on, B 0.117 with slip and radius, 38.1 m): SLAM stayed within 5 cm of the truth, yet the
truck left the tour by 1.5-2.5 m at three cross-track failures -- the steering was saturated. Windows with the
command on its limit (0.262 rad) for 0.5 s or more at over 0.15 m/s, the curvature the truck actually drove
(dyaw / ds) against the tracker's 0.36:

| Run | Moving time on the limit | Driven curvature p10 / p50 / p90 |
|---|---|---|
| clean4 (no defects) | 17 % | 0.309 / 0.321 / 0.343 |
| s2 (slip, radius) | 40 % | 0.283 / 0.316 / 0.371 |
| s1 (play only, no learner) | 83 % | 0.207 / 0.243 / 0.324 |
| 1210a (play, slip, radius, no learner) | 75 % | 0.204 / 0.239 / 0.311 |
| 26811 (the same, learner on) | 54 % | 0.236 / 0.268 / 0.333 |

A play-free truck drives 0.32 at the limit, over the planner's 0.29; with the play it drives 0.24-0.27, under it, so
every tour curve is on the limit with nothing left to correct. The inverse works only inside the limit; it moved the
median from 0.243 to 0.268. The reach agrees with the limit minus half the play: kappa(0.262 - 0.0585) = 0.2885 on the
model, times the play-free truck's 0.321 / 0.3665 = 0.876 gives 0.253 (s1: 0.243).

Rule: the planner's and tracker's curvature are scaled by `s = kappa(delta_max - h) / kappa(delta_max)`, with
`kappa(d) = tan d / (L + tan d * T / 2)` (`chassis_contract.kinematic_curvature_limit_inv_m`'s form), `delta_max`, `L`,
`T` the chassis model's drive geometry (not a constant), and `h` the vehicle's known half play. The planner keeps its
79 % and the tracker its 98 % of what the wheels reach. `h = 0` leaves both untouched (no scaling at all). For the
measured chassis, h 0.0585 gives s 0.787: planner 0.228, tracker 0.283.

- Core: `forklift_core.control.steering_play.play_curvature_scale(wheelbase_m, track_m, max_steering_rad,
  half_play_rad) -> float` (1.0 at h 0; refuses h < 0 or h >= delta_max).
- Runner: `--steer-half-play-rad` (default 0, the planner's assumed half play -- a vehicle setting, apart from the
  injected `--steer-backlash-rad`, so it can be set wrong on purpose). Applied where the settings are read, before
  any planner config is made; `result["curvature_play"] = {half_play_rad, scale, planner_inv_m, tracker_inv_m}`.
  The travel planner config in the result follows, so a tour planned from that result follows too. Registered in
  the near-field contract's run-specific arguments.
- `tools/survey_tour.py --steer-half-play-rad` scales the result's `travel_planner_config.curvature_limit_inv_m` with
  the result's `chassis_model.drive_geometry` (for a tour from a run made without the argument; a result already
  scaled is refused, never scaled twice); the tour report records it and the tour file's plan input carries the
  scaled limit, so the probe's replans keep it. A tour made with h is driven with the same h (`EXTRA_ARGS`).
- The real truck is unchanged here. Its numbers (config/real/vehicle.yaml, 2026-12-08): steering map +-45 deg (an
  unmeasured ideal-bicycle table), mechanism ends measured +-30.32 deg (0.529 rad), AUTO capped at
  `auto_curvature_inv_m` 0.3616 (q 0.234 rad), backlash `STEERING_BACKLASH_RAD` 0.117 (provisional, h 0.0585). The
  binding limit there is the software AUTO cap, not the mechanism: q 0.234 + h 0.0585 = 0.293 is still well inside
  0.529. So the real form is a separate decision with 3.1b (keep the cap and let the inverse command past it up to
  the ends minus the margin, or cap at q minus h); when it changes the operating curvature it goes through the runs29
  replay gate and HIL (lead condition 2). This PR's runner change is default off; the runs29 gate is run anyway.

CPU first (planned paths only, at planner 0.228 against 0.29): `tools/chassis_ad_cases.py --kappa` (A-D),
`tools/riibotics_scenario_paths.py` (aisle, trailer; a `--kappa` argument added), `tools/bay_planning_sweep.py
--curvature` (factory, seeds 0-24), and the survey tour regenerated for the b117 scene. A case that plans at 0.29 and
not at 0.228 is listed; the lead decides whether the rule goes on with it. Isaac: the b117nospin settings on the new
tour with h 0.0585, learner off and on, once each (after the map session's PR-2b); the learner PR merges with this.

Codex curvature review 1 (2026-12-10), four P2 taken in: (1) the tour is driven through TELEOP, whose 0.36 cap the
probe's TourDriver scales by -- with a half play the live arbiter's teleop curvature cap takes the same scale; (2) a
tour and a run with different half plays went together silently -- the tour file records its half play (absent: 0),
the survey launcher refuses a TOUR whose half play is not EXTRA_ARGS' before Isaac starts, and the survey verdict's
tour check fails on it; (3) the runner records the half play in its arguments, so a tour from such a result was
scaled twice -- refused; (4) the loaded curvature rule was measured without the play's loss -- the two are refused
together. P3 not taken: the CPU sweep rounds its scaled curvature to four places (names and inputs alike).

Codex curvature review 2 (the last round), three P2 taken in without a further round: a tour planned from a result
whose run already had h, without the option, records that h and its scale (it keeps the scaled limit); the launcher
reads `--steer-half-play-rad` as the runner does (the `=` form, the last one wins); the probe run directly drives a
tour only when the session's published teleop cap is 0.36 times the tour's scale (else `half_play_mismatch`).

CPU result (UBAI job 1130930, run 20261210T004014Z, planner 0.29 against 0.2283):

| Set | 0.29 | 0.2283 | What changes |
|---|---|---|---|
| A-D, measured-basis placements (6) | 6 / 6 | 6 / 6 | B0 backs up first (gear changes 0 -> 1); C0 4.3 -> 9.5 m, C and D longer |
| A-D, provisional 2 m placements (6) | 6 / 6 | 4 / 6 | B, B0 no_path |
| Factory, 25 seeds, whole mission | 25 / 25 | 25 / 25 | planning 1.4 -> 3.2 s mean, 5.0 -> 11.3 s max (ladder budget 20 s) |
| Riibotics trailer | 8 / 8 | 8 / 8 | none |
| Riibotics narrow aisle | 11 / 11 | 7 / 11 | the width-scale aisle (2.12 m): four cases no_path at transport or return home |

68 of the 204 Riibotics cases are refused at their start pose under both limits. Lead 2026-12-10: the rule goes on
(default h 0, defect runs only); the four aisle cases are recorded -- a truck that really has this play not passing a
2.12 m aisle is a physical fact. Before an operating default changes, the real form that keeps the curvature (the
inverse commanding past the AUTO cap) is checked first, and only an aisle still blocked then is looked at on its own.

### 3.4b The survey tour plans at the measured reach (lead 2026-12-11)

26860 (learner on, play 0.117, h 0.0585) arrived with 8 tracker failures, 1 stall and 9 replans. Classified from its
records: no failure near the start or an obstacle (nearest occupied cell >= 1.4 m), localization <= 0.09 m except one
(0.41 m), steering following its command. Four of the five cross-track failures fit one picture: 2-4 m after a cusp on
an arc planned at the limit 0.228 1/m with the curvature command at its cap 0.283, the truck realizing only
0.224-0.237 -- no curvature left to correct a cusp's leftover error with. Why the reach falls short of the rule: the
inner wheel came within 0.007 rad of limit - half play (0.196 against 0.203 rad), but the body realized only ~0.86 of
that angle's kinematic curvature (tyre slip; clean4, without defects, 0.89): 0.238 / 0.283 = 0.84.

Same-seed pairs (snapshot `reach_47139cc09` = 3ebb3c350 + the `--reach-ratio` change, planner 0.228 against 0.192, drive
cap 0.283 both; criterion pre-registered in ws1 `test_runs/survey_defects_tour/seed20_criteria.txt` before seed 20):

| | seed 98 0.228 | seed 98 0.192 | seed 20 0.228 | seed 20 0.192 |
|---|---|---|---|---|
| End | arrived | arrived | arrived | arrived |
| Tracker failures / stall | 8 / 1 | 2 / 0 | 8 / 0 | 1 / 0 |
| Replans | 9 | 2 | 8 | 1 |
| Cusp stall releases | 18 | 3 | 16 | 7 |
| Distance (truth) | 400.6 m | 444.3 m | 401.7 m | 429.0 m |
| Moving sim time | 1825 s | 2048 s | 1821 s | 2000 s |

Lead decision: 0.84 (`steering_play.PLAY_REACH_RATIO`) is the default of a played survey tour's planner (initial plan
and replans; `survey_tour.py plan --reach-ratio` overrides and replaces the ratio a result's run applied; h 0
unchanged). The runner's mission planner keeps the plain play scale: on CPU at 0.1917 (UBAI 20261211T085953Z against
20261210T004014Z) the measured-basis A-D cases went 6/6 -> 3/6 (C, D, B0 no_path), the factory missions 25/25 -> 24/25
(seed 13 approach timeout), Riibotics unchanged. Next: the mission planner tries 0.84 first and falls back to the full
play-scaled limit when it finds no path (narrow cases such as C and D at the limit, open ones with the margin), with the
seed 13 timeout looked at in the same ladder.

### 3.5 The wheel radius (26800, 2026-12-10; memo, not implemented)

26800 (radius error 1 % alone, no slip, no play) drove the tour and left map nodes 0.136 m / RMSE 0.060 m off the
world against clean4's 0.077 / 0.037 -- the same as S2 (slip + radius + A2: 0.132 / 0.057). S2's world-check failure
is the radius error; the slip's share is negligible. SLAM settings stay as they are (lead).

Today's path for the real truck: S8 (a straight floor run against a tape, three trials) -> `tools/real_calibrate.py
wheel-radius` -> it patches `config/real/vehicle.yaml` `wheel_radius.left/right` with its provenance ->
`RealVehicleConfig.wheel_radius_m` -> `RealOdometry` (distance = mean of the two wheels' rotation x radius). Nothing is
missing in code; the measurement itself waits for the hardware day.

Memo (lead's question, 2026-12-10): a slow on-line estimate of the radius scale from the spin guard's two-scan ICP, so
a wrong tape reading corrects itself.
- Input: the spin guard already matches two scans about a metre or more apart and reports the measured travel and its
  information along the travel. On a straight, constant-speed stretch the guard did not flag, the ratio
  r = ICP distance / encoder distance is the radius scale.
- Feasible in principle. Rough size (an estimate, not measured): one pair's ICP distance is good to about 1-2 cm, so
  one 2 m pair reads the scale to about 1 %, no better than the tape; the median of some 50 pairs gets to about 0.2 %.
  A survey tour has hundreds of straight metres, so one tour is enough to see a 1 % error.
- What must be kept out: (1) slip -- it makes the encoder long and r small, so only pairs the guard passed, and only
  at constant speed (no starting or braking); (2) corridors -- the match is blind along a corridor's axis, so only pairs
  whose information along the travel clears the guard's own bar; (3) turns -- straight only (|curvature| small), which
  also means it reads the mean of the two radii, not their difference (the difference shows as heading drift, which
  the gyro covers; the left / right split stays with the tape).
- How it would act: recorded as an estimate beside the tape value, applied to the odometry only after N pairs, inside
  a band around the tape value (say +-3 %), moving slowly (a median over a window, not per pair), and shown to the
  operator; vehicle.yaml is never rewritten by the truck. A large disagreement with the tape is a warning to re-measure,
  not a silent override.
- Check before trusting it: the radius-only run (26800's settings) with the estimator recording only -- it should read
  0.99-1.01 of the injected scale -- and a defect-free run, where it should read 1.000 within its own spread.
- Open: whether SLAM's localized pose over 5 m stretches (map-anchored, more accurate per metre) is a better ruler than
  the two-scan ICP; it is coupled to the odometry prior in mapping mode, less so on an accepted map.

### 3.3 Traction loss on the plant side (`--wheel-spin-seed`, lead 2026-12-10)

The slip of 1 only changes what the encoders count; the real truck can also spin its wheels without going. With a
seed, an event of 1.5 s (an estimate) at a start or while moving, at most one per 40 s plus U(0, 20) s from the seed:
every wheel target is zero for its length (the truck does not go) and the encoders count the rear rotation last
commanded (zero once the applied command is zero). Default off, a team-spec encoder only. Read in S3 with the
speed control, the follower and the stall verdicts, and the hold-release jumps (insert / lift / extract odometry
alone) next to the same seed without defects.

### 3.2 Runs

Isaac, few: the defect survey with the inverse on at B 0.117 (all four defects), then B 0.08 and 0.15 once each; the
baseline (no defects) with the trim on once, to show it changes nothing when there is nothing to trim. If all pass,
a later PR turns it on in the operating launchers (runs29, HIL).

Learner decision (lead 2026-12-10, answering the user's "does the play have to be learned?"; fixed before the runs):
two Isaac runs on the tour planned at h 0.0585 (job 26840), b117nospin settings, `--steer-half-play-rad 0.0585`,
learner off and on, nothing else different.
- Finished = the probe's tour `end` is `arrived`. Tracking error = the truth base pose's distance to the planned tour
  path, p95 and max over the run.
- Off finishes -> the learner is not merged; the real truck takes the hardware day's measured play into its config
  and uses the curvature allowance alone (a fixed inverse only if that is not enough).
- Only on finishes, or on lowers the tracking error clearly (p95 lower by at least 30 % and by at least 0.10 m) ->
  the learner goes in with the curvature rule.
- Both fail -> reported as is, no merge of the learner; the next step is decided then.
- No further learner work until this is read.

Read (2026-12-10, jobs 26859 off / 26860 on, snapshot defects_3ebb3c350, tour `tour_s98_h0585.npz` 361.6 m):

| | Learner off (26859) | Learner on (26860) |
|---|---|---|
| Tour end | replan_failed at 66.7 m | arrived, 384.9 m driven |
| Tracker failures / replans | 9 / 8 (first at 20.3 m) | 8 / 9 (first at 30.3 m) |
| Distance to the planned tour p50 / p95 / max | 0.245 / 0.935 / 1.026 m (66.7 m only) | 0.108 / 0.802 / 2.429 m |
| Map nodes against the world, max / RMSE | 0.051 / 0.020 m (short run) | 0.183 / 0.084 m (world check fails) |

Off does not finish and on does: by the rule above **the learner goes in with the curvature rule**. The on run's world
check failure is the 1 % radius error (3.5: 26800 alone gave 0.136 m over 330 m; this tour is longer), not the play;
its max distance to the plan (2.4 m) is a replan's detour, the p50 halves.
Limit (lead 2026-12-10): one run each way is thin evidence, and the on run still had 8 tracker failures and 9
replans; where they happen (curves, cusps, starts) is the next robustness item after the merge.


## 4. Self-review

- Codex plan review round 1 (2026-12-10), five P2, no P1: (1) the live console's `steering_rad` sent the wheel side
  to the tour driver -- now the motor side; (2) repeated events let the moving kinds pre-empt starts and stops -- the
  least-used eligible kind is taken and the counts are reported; (3) the age table underestimates a slip's error --
  the run is read as a stress test; (4) `GYRO_MODEL` must be set with the a2 layer; (5) `moving.ok` needs a rigid run
  and the comparison needs the baseline's other settings -- both in 2. P3 not taken: a defect run's encoder replay
  (the replay rebuilds counts from the true angles) does not match; the survey verdict reads the truth directly.
