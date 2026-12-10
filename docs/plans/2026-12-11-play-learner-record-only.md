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
[--distance-scale K] [--out learn.json]` -- prints and writes the learned half-play per side, what taught each and
whether the approach crossed the play.

Inputs:

- STATE rows: `mcu_time_us`, `host_ns` (the receipt), `boot_id`, `steering_rad` (the motor-side KTH angle q, +q a left
  turn), `wheel_count_left` (int32, forward +; differences taken modulo 2³²), `fault_flags` (the left encoder's
  lost-count bits). Left wheel only: the right MT reads wrongly since 2026-12-08.
- The console's cycle rows: `now_ns`, `armed`, `port`, `applied.steering_rad[0]` (the host's steering target put on
  the port).
- The IMU record (`steer_yaw.load_imu`), the same host boot as the console's (headers' `host_boot_id`).

**Time.** The console reads STATEs at 50 Hz in batches that share one `host_ns` (Codex plan review 1 P1), so a STATE's
time is its MCU time plus an offset: per boot, the least `host_ns - mcu_time` over the last 10 s (the transport
delay's floor, following the MCU clock's drift). The IMU's `host_ns` is its callback time (a few ms late); the yaw is
integrated over each interval's own ends (`gyro_yaw.yaw_change`), a few ms off on both ends alike.

**Bias and axis:** still windows (`steer_yaw.still_windows` on the timed series) and `bias_and_up`, the fit's own; an
interval is used only with a still window ending within `BIAS_REACH_S` (120 s) before it and one starting within it
after (the fit's rule).

Per STATE interval [tᵢ, tᵢ₊₁] of one boot:

- commanded: the last cycle row at or before tᵢ is armed, `port` `queued` and has a target -> `learner.target([cmd],
  [qᵢ], limit)`, the table's end angle as the limit; otherwise `follow(qᵢ)`;
- ds_L from the left counts (x `--distance-scale`, ⑥'s tape check), dψ = `yaw_change(tᵢ, tᵢ₊₁)`, ds = ds_L + track ·
  dψ / 2, and the yaw turned into the learner's wheel angle through the truck's table: dψ' = ds · tan(map.angle(dψ /
  ds)) / L (the current table samples tan(q) / 0.66, so dψ' is dψ to the interpolation);
- broken (`follow(qᵢ)` then `observe(ds, 0)`: the learner's window clears and the travel still counts against its 13 m):
  not commanded, a gyro gap, the left lost-count bit, an MCU time step over 50 ms (a dropped or invalid STATE), the
  curvature outside the table, no bias on both sides; otherwise `observe(ds, dψ')`.

The learner is built as the simulation builds it: the vehicle's wheelbase, `max_half_rad` = the provisional
`STEERING_BACKLASH_RAD / 2` (0.0585 rad), the defaults for the rest (`learn_m` 4 m a side within `learn_travel_m`
13 m driven, learning only within 0.05 rad of straight).

**What the learner cannot see by itself** (Codex plan review 1 P1): an approach that did not cross the whole play
(a weave of +-0.05 rad inside a 0.117 rad play) reads the motor's swing as the play and still fills its metres. The
replay tracks the motor's travel since its last reversal (5 mrad hysteresis); learned metres whose approach span is
under the provisional full play (0.117 rad) are counted as `uncrossed`. Each learning window's gap before the cap is
kept (`SteeringPlayLearner.last_reading`, recorded only; the learner's values do not change), so the metres read at
the cap are counted (Codex P2: a side capped on every window still ends near 0.0574, not at 0.0585).

Output (`learn.json`): `learner.record()`; per side (`up`: q rising into the angle, `down`: falling) the learned metres,
`uncrossed_m`, `capped_m`, the median gap before the cap, `complete` (its 4 m) or `short`; `full_play_rad` =
half_up + half_down (④ measures the full play); the intervals by fate; the time offsets' spread; the inputs' sha256.
Exit 0: both sides complete with no uncrossed or capped metres; 1: a side short, uncrossed or capped (written
anyway); 2: a refused input (two host boots, no overlap, no still window, no state).

## 3. Order sheet row ④a

The IMU recorder is ⑥'s, as its own part so it never enters ⑥'s fit (a retry takes another lower-case part name):

1. console restarted with `TELEOP_EXTRA='--camera off'` (as ⑥), `HW_DAY=<day> HW_PART=play bash
   tools/hwday/jetson_steer_yaw.sh check`, then `... start`; the truck standing 20 s;
2. forward only, slowly, three times each way in turn (about 12 m):
   - **up:** standing, the stick to the right until q is below -0.15 rad, back to the centre, then roll 2 m;
   - **down:** standing, the stick to the left until q is above +0.15 rad, back to the centre, then roll 2 m;
3. stand 20 s, `... stop`, `HW_DAY=<day> HW_PART=play bash tools/hwday/jetson_steer_yaw.sh fetch` (a part copies
   `imu.jsonl` and the console's `teleop.jsonl` side by side, without fitting);
4. laptop: `python tools/steer_play_learn_replay.py --teleop data/jetson_check/<day>/steer_yaw-play/teleop.jsonl --imu data/jetson_check/<day>/steer_yaw-play/imu.jsonl --out data/jetson_check/<day>/steer_yaw-play/learn.json`
   (after ⑥, add `--distance-scale` from its tape check).

Pass: exit 0, `full_play_rad` and the two half-plays written on paper beside ④'s floor play. The inverse stays off;
the comparison is the lead's, unloaded and forward only (a loaded run or a reverse run is a separate part).

## 4. Tests (first)

A synthetic pair of records from a play model (the motor follows the command at 0.5 rad/s, the wheel trails it by a
per-side play, yaw rate = v x the table's curvature at the wheel; STATE at 100 Hz delivered in 50 Hz batches sharing a
receipt time, gyro 200 Hz with a bias and a tilted up axis, still windows at both ends; the order sheet's legs): the
learned half-plays within 3 mrad of the model's (0.030 up, 0.020 down) with no uncrossed or capped metres; no play ->
both near 0; a weave inside the play -> uncrossed metres, exit 1; a play past the cap -> capped metres, exit 1; no
armed queued command -> nothing learned; a gyro gap or a lost-count stretch is not learned across; two host boots
refused; the batch-shared receipt times do not move the result (timed by the MCU clock).

## 5. Self-review

- Codex plan review 1 (2026-12-11), two P1, three P2:
  - P1: STATE receipt times are 50 Hz batches; yaw and distance misalign. Taken: STATEs timed by the MCU clock and a
    per-boot offset.
  - P1: a weave inside the play fills both sides' metres with the weave. Taken: the order sheet's legs start past the
    play on the other side; the replay counts learned metres whose approach did not cross the provisional play.
  - P2: the cycle row's target is the host's, held or refused commands remain in it; a not-commanded tick must break
    the window and count its travel; invalid KTH rows, reboots and gaps must break it. Taken: armed and `queued`
    only; every break as `follow` + `observe(ds, 0)`; MCU steps over 50 ms, boots, gyro gaps and lost counts break.
  - P2: signs and units agree (q + left, the up-axis gyro + counter-clockwise, counts forward +); the table is an
    interpolated one; handle ds near 0, the table's range and the distance scale. Taken.
  - P2: the cap and the comparison: ④ measures the full play (half_up + half_down); a capped side ends near 0.0574.
    Taken: `full_play_rad`, `capped_m` from the gap before the cap, forward and unloaded only.
  - P3: `check` first with the console at `--camera off`, a retry needs another part name. Taken.
