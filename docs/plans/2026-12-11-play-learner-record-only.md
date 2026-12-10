# The steering play learner on the real truck, record only (3.1b, 2026-12-11)

- **Sensor: the D435i gyro** (its raw yaw rate, 200 Hz), recorded by `tools/imu_record.py` beside the teleop console,
  exactly as the steering-yaw field sheet (order sheet ⑥, `tools/hwday/jetson_steer_yaw.sh`) records it. Not the
  odometry pose (it turns with the measured motor-side steering, so it cannot see the play) and not the SLAM heading
  (`docs/plans/2026-12-10-sim-real-defects.md` 3.1b (b)).
- Asked by: the lead, 2026-12-11, item 2 of the real-truck preparation ("3.1b input, record-only first, up to the
  order sheet's ④a command"). The learner itself is `forklift_core.control.steering_play.SteeringPlayLearner`
  (3.1, merged with the curvature rule); this PR gives it the real input and nothing else.

## 1. What changes from 3.1b as first written

3.1b planned the real loop to feed the learner live (AUTO ticks, before the command assembly), with a record-only
mode first. Record-only means the inverse is never applied, so the learner's output never reaches the truck; the
same learner run **offline over the teleop and IMU records** gives the same learned values without touching the
live loop (no bridge, firmware or core change, so no HIL). The live wiring is a later PR, and only if the day's
learned values agree with the floor measurement (④) -- the condition for turning the inverse on anyway.

## 2. Tool

`tools/steer_play_learn_replay.py --teleop teleop.jsonl --imu imu.jsonl [--vehicle config/real/vehicle.yaml]
[--out learn.json]` -- prints and writes the learned half-play per side and how much travel taught each.

Inputs, read with `forklift_core.plant.steer_yaw`'s loaders (the same host-clock and cut-line rules as the fit):

- STATE rows: `host_ns`, `steering_rad` (the motor-side KTH angle q), `wheel_count_left`, the left encoder's lost-count
  flags (`enc_bad`). Left wheel only: the right MT reads wrongly since 2026-12-08.
- The console's cycle rows: `now_ns` and `applied.steering_rad`, the steering command sent (the learner's target).
- The IMU: gyro and accelerometer; the bias at the still windows and the up axis from gravity
  (`steer_yaw.still_windows` + `bias_and_up`, the fit's own), `gyro_yaw.yaw_change` over each STATE interval.

Per STATE interval [tᵢ, tᵢ₊₁]:

- target: the last cycle row's `applied.steering_rad` at or before tᵢ; none, or null -> `follow(qᵢ)` (not
  commanded: no reading);
- `learner.target([cmd], [qᵢ], limit)`, with the table's end angle as the limit;
- dψ = `yaw_change(tᵢ, tᵢ₊₁)`; ds_L from the left counts; ds = ds_L + track · dψ / 2 (the rear axle's middle, as the
  fit's `ds_centre_m`); the interval's yaw turned into the learner's wheel angle through the truck's steering table:
  dψ' = ds · tan(map.angle(dψ / ds)) / L, so `atan(L dψ' / ds)` is the table's q for the measured curvature (with the
  current ideal-bicycle table, dψ' = dψ);
- a gyro gap (`yaw_change` None) or a lost left count -> `follow(qᵢ)` and the step not observed (the window breaks);
  otherwise `learner.observe(ds, dψ')`.

The learner is built as the simulation builds it: the vehicle's wheelbase, `max_half_rad` = the provisional
`STEERING_BACKLASH_RAD / 2` (0.0585 rad), the defaults for the rest (`learn_m` 4 m a side within `learn_travel_m`
13 m driven, learning only within 0.05 rad of straight).

Output (`learn.json`): `learner.record()` (`half_up_rad`, `half_down_rad`, `learned_m_up/down`, `driven_m`), each side
`complete` (its 4 m) or `short`, `at_cap` when a side ends at `max_half_rad` (a larger true play is not seen), the
intervals by fate (observed, not commanded, gyro gap, lost count), the inputs' sha256. Exit 0 both sides complete, 1
a side short or at the cap (written anyway), 2 a refused input (two host boots, no overlap, no still window).

## 3. Order sheet row ④a

The IMU recorder is ⑥'s, as its own part so it never enters ⑥'s fit:

1. `HW_DAY=<day> HW_PART=play bash tools/hwday/jetson_steer_yaw.sh start` (console running with
   `TELEOP_EXTRA='--camera off'`, as ⑥), the truck standing 20 s;
2. teleop 10-15 m slowly, near straight, steering gently left and right in turns (each held 1-2 m), then stand 20 s;
3. `... stop`, `HW_DAY=<day> HW_PART=play bash tools/hwday/jetson_steer_yaw.sh fetch` (a part copies `imu.jsonl` and the console's `teleop.jsonl` side by side, without fitting);
4. laptop: `python tools/steer_play_learn_replay.py --teleop data/jetson_check/<day>/steer_yaw-play/teleop.jsonl --imu data/jetson_check/<day>/steer_yaw-play/imu.jsonl --out data/jetson_check/<day>/steer_yaw-play/learn.json`.

Pass: exit 0, the two half-plays written on paper beside ④'s floor play. The inverse stays off; the comparison is the
lead's (as the row says now).

## 4. Tests (first)

A synthetic pair of records from a play model (the motor follows the command, the wheel trails it by a per-side play,
yaw rate = v tan(wheel) / L; STATE at 100 Hz, gyro 200 Hz with a bias and a tilted up axis, still windows at both
ends): the learned half-plays within 3 mrad of the model's (0.030 up, 0.020 down); no play -> both near 0; no
command rows -> nothing learned (exit 1); a gyro gap or a lost-count stretch is not learned across; two host boots
refused (exit 2); the table's dψ' equals dψ with the ideal-bicycle table.

## 5. Self-review

(Codex plan review to follow.)
