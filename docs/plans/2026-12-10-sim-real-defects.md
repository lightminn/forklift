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

## 4. Self-review

- Codex plan review round 1 (2026-12-10), five P2, no P1: (1) the live console's `steering_rad` sent the wheel side
  to the tour driver -- now the motor side; (2) repeated events let the moving kinds pre-empt starts and stops -- the
  least-used eligible kind is taken and the counts are reported; (3) the age table underestimates a slip's error --
  the run is read as a stress test; (4) `GYRO_MODEL` must be set with the a2 layer; (5) `moving.ok` needs a rigid run
  and the comparison needs the baseline's other settings -- both in 2. P3 not taken: a defect run's encoder replay
  (the replay rebuilds counts from the true angles) does not match; the survey verdict reads the truth directly.
