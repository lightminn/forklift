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

**Span.** Only the console's STATEs inside the IMU record's span are replayed: a part's own record, so a retry in the
same console session starts a fresh learner (Codex impl review 1 P2: the earlier part used up the 13 m).

**Time.** The console reads STATEs at 50 Hz in batches that share one `host_ns` (Codex plan review 1 P1), so a STATE's
time is its MCU time plus an offset: per boot, the least `host_ns - mcu_time` in each 10 s of MCU time and a straight
line through those floors (the transport delay's floor and the clocks' drift; monotone, so the MCU's order and spacing
are kept -- Codex impl review 1 P2: a moving window's minimum mapped two STATEs to one time when the batch size
changed). The IMU's `host_ns` is its callback time (a few ms late); the yaw is
integrated over each interval's own ends (`gyro_yaw.yaw_change`), a few ms off on both ends alike.

**Bias and axis:** still windows (`steer_yaw.still_windows` on the timed rows with a valid angle, a window holding a
row with a lost left count dropped -- Codex impl review 2 P2) and
`bias_and_up`, the fit's own; a moving interval is used only with a still window ending within `BIAS_REACH_S` (120 s)
before it and one starting within it after (the fit's rule).

Per STATE interval [tᵢ, tᵢ₊₁] of one boot:

- commanded: the last cycle row at or before tᵢ is armed, `port` `queued` and has a target -> `learner.target([cmd],
  [qᵢ], limit)`, the table's end angle as the limit; otherwise `follow(qᵢ)`;
- ds_L from the left counts (x `--distance-scale`, ⑥'s tape check), dψ = `yaw_change(tᵢ, tᵢ₊₁)`, ds = ds_L + track ·
  dψ / 2, and the yaw turned into the learner's wheel angle through the truck's table: dψ' = ds · tan(map.angle(dψ /
  ds)) / L (the current table samples tan(q) / 0.66, so dψ' is dψ to the interpolation);
- standing (|ds_L| under the learner's 1e-4 m): `target` with the command, then `observe(ds, 0)` -- the stick is turned
  standing, and the side the motor pushes from must follow it;
- broken (`follow(qᵢ)` then `observe(ds, 0)`: the learner's window clears and the travel still counts against its 13 m):
  not commanded, a gyro gap, the left lost-count bit, the curvature outside the table, no bias on both sides;
- a break in the record (a boot change, an MCU time step over 50 ms on the MCU's own clock, an invalid KTH angle): the same, the distance
  counted only within one boot, and the approach history below starts again;
- otherwise `observe(ds, dψ')`.

The learner is built as the simulation builds it: the vehicle's wheelbase, `max_half_rad` = the provisional
`STEERING_BACKLASH_RAD / 2` (0.0585 rad), the defaults for the rest (`learn_m` 4 m a side within `learn_travel_m`
13 m driven, learning only within 0.05 rad of straight).

**What the learner cannot see by itself** (Codex plan review 1 P1, impl review 1 P1): an approach that did not cross
the whole play (a weave inside the play, or legs from +-0.151 rad on a 0.2 rad play) reads the motor's swing as the
play and still fills its metres; an overshoot past the centre leaves the learner's side opposite to the push. The
replay tracks the motor's travel since its last reversal (5 mrad hysteresis). Each learned step must come from a
reversal at least `CROSS_RAD` = 0.25 rad away (the order sheet's legs start at 17 deg, 0.30 rad) in the direction of
the learner's side; otherwise its metres count as `uncrossed` or `mismatch`. Whether the approaches crossed the
whole play needs the play measured on the floor (row 4, its KTH angles read from that record afterwards):
`--floor-play-rad`, and the least approach must be at least that plus 0.03 rad (`crossing`); without it the crossing
is `not_checked` and said so (Codex impl review 2 P2: the learner's capped halves cannot show a play larger than the
approach -- a 0.52 rad play approached from +-0.30 rad read 0.079 rad). Each learning window's gap before the cap is kept
(`SteeringPlayLearner.last_reading`, recorded only; the learner's values do not change); a side is `at_cap` when its
median gap is past the cap (Codex impl review 1 P2: one noisy window past it is not a capped side).

Output (`learn.json`): `learner.record()`; per side (`up`: q rising into the angle, `down`: falling) the learned metres,
`uncrossed_m`, `capped_m`, the median gap before the cap, `complete` (its 4 m) or `short`; `full_play_rad` =
half_up + half_down (④ measures the full play); the intervals by fate; the time offsets' spread; the inputs' sha256.
Exit 0: both sides complete with no uncrossed or mismatched metres, neither at the cap, and (with the floor play)
every approach past it; 1 otherwise, each reason a `PROBLEM` line (written anyway); 2: a refused input (two host boots, no
overlap, no still window, no state).

## 3. Order sheet row ④a

The IMU recorder is ⑥'s, as its own part so it never enters ⑥'s fit (a retry takes another lower-case part name):

1. console restarted with `TELEOP_EXTRA='--camera off'` (as ⑥), `HW_DAY=<day> HW_PART=play bash
   tools/hwday/jetson_steer_yaw.sh check`, then `... start`; the truck standing 20 s;
2. forward only, about 0.15 m/s, three times each way in turn (about 12 m):
   - **up:** standing, steer right to about -17 deg (the display) and let go; press R2 very lightly so the steering
     returns to 0 deg (as ⑥'s straight runs), wait until the display stops near 0 deg, then roll 2 m;
   - **down:** the same from about +17 deg on the left;
3. stand 20 s, `... stop`, `HW_DAY=<day> HW_PART=play bash tools/hwday/jetson_steer_yaw.sh fetch` (a part copies
   `imu.jsonl` and the console's `teleop.jsonl` side by side, without fitting);
4. laptop: `python tools/steer_play_learn_replay.py --teleop data/jetson_check/<day>/steer_yaw-play/teleop.jsonl --imu data/jetson_check/<day>/steer_yaw-play/imu.jsonl --out data/jetson_check/<day>/steer_yaw-play/learn.json`
   (after ⑥, add `--distance-scale` from its tape check; a retry's folder is `steer_yaw-<part>`).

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
- Codex implementation review 1 (2026-12-11), one P1, four P2 (two more found in testing: standing ticks must still
  give the learner its command, and the reversal tracker never left its first state):
  - P1: the approach check did not check the direction (an overshoot past the centre passed at 0.000 rad on a 0.050
    rad play) nor prove the play was crossed (+-0.151 rad legs on a 0.200 rad play passed at 0.100). Taken: the
    direction must be the learner's side, the span at least 0.25 rad (legs from 17 deg), the learned play 0.03 rad under
    the least approach; both cases are tests and fail now.
  - P2: a retry in one console session spent the 13 m on the earlier part. Taken: only the IMU record's span.
  - P2: the moving-minimum offset was not monotone. Taken: a line through 10 s floors per boot.
  - P2: breaks kept the approach and summed counts across boots. Taken: the approach restarts, counts only in a boot.
  - P2: the bias from rows with lost counts and a loose before/after rule; one noisy window past the cap failed. Taken:
    trusted rows, the fit's strict rule, `at_cap` from the side's median gap.
  - P3: the row's wording in degrees, R2 for the centre return, the retry's folder. Taken.
- Codex implementation review 2 (2026-12-11): no new P1, three P2.
  - P2: removing the lost-count rows let the rows around them join into one still window (a 0.030/0.020 play read
    0.043/0.011 at exit 0). Taken: windows from the valid-angle rows, a window holding a lost row dropped.
  - P2: the 50 ms break judged on the host-time line (a +30 ppm drift turned an exact 50 ms into a break). Taken: the
    MCU's own spacing.
  - P2: the approach-versus-learned-play check could never fail (the halves are capped at 0.117 in all). Taken: the
    floor play from row 4 (`--floor-play-rad`), `not_checked` without it.
  - P3: the 0.055 rad test also asserts exit 0. Taken.
- Codex implementation review 3 (2026-12-11, the PR's last): no new P1, two P2, both taken without a fourth round --
  row 4a's acceptance now separates the day's record (exit 0) from the final use (the rerun with row 4's play, exit 0
  and `crossing` `crossed`); `--floor-play-rad 0` is accepted (a play not seen on the floor).
