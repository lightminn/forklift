# B3 -- the insert-depth check on the real truck, observe only

Lead 2026-12-11 (item 3 of the hardware-day preparation order): the real loop runs stage B's check with the truck's own
A2M12 scans and records it; nothing about the motion changes. Stage B and its Isaac results:
`docs/plans/2026-12-10-insert-depth-lidar-check.md` (B1 core, B2a observe, B2c cost, B2b re-drive). Status: plan.

## 1. What it is for

The check measures the truck's travel along the insert from two standing LiDAR scans (`P0` before the insert, the end
scan after it) and compares it with the distance to the planned goal. In Isaac it saw the S3 shortfall within 2.3 mm of
the truth. On the truck nobody knows yet how it reads real A2M12 scans (noise, reflections, the 0.25 mm quantisation,
people in the hall), how often it is `unmeasured`, or what it costs on the Jetson inside a running mission. B3 records
exactly that, with both raw scans kept so that every insertion can be judged again offline. A re-drive on the truck
(B3b) is a later decision on these records.

## 2. Ruled out

- **The core's own B2a path.** `core._insert_depth_p0` / `_insert_depth_end` run `observe_insertion` synchronously at
  the arrival tick (0.08-0.2 s on ws1 and the laptop, the first call in a process about 2 s with scipy's import); the
  real tick waits from 30 ms and takes the emergency path past 60 ms. The core option stays `off` on the real truck
  (the real assembly never sets it), and the hook `insert_depth_last_scan` stays unimplemented there.
- **A thread in the loop's process.** The recognition worker is a thread, but its work is a few large numpy calls; the
  check is about 48 small matches in Python (leave-outs) that hold the interpreter most of the time. A separate process
  keeps the tick's timing and a crash in the check out of the loop.
- **Waiting for a scan before the lift.** At the insert end the core lifts on the tick its still span is confirmed, so a
  scan wholly inside the stand before the lift rarely exists. Holding the lift for one would change the timing, which
  observe must not do.

## 3. Design

New module `src/forklift_core/live/insert_depth_real.py` (pure, no loop imports) and a small wiring in the loop.

**Inputs the loop offers (each in a `try`, never raising into the tick):**
- every layer scan the run's scan feed takes (`RealScanSource` -> `real_run.scan_feed`, beside `standstill.offer`):
  `first_s`, `last_s` (with the stamp uncertainty), angles, ranges, `valid`, `self_hit`, `limit_m`;
- per tick: core time, the odometry pose (`loop.odom_pose`), `odom_continuous`, the newest STATE lift;
- every IMU accel interval the loop takes (`_pull_imu`, beside `imu_watch.add_interval`), kept about 10 s;
- the core's phase transitions (`state["transitions"]`, new entries since the last look, as `_standstill_tick` reads
  `operator_checks`), the applied correction's rear at those ticks (`core.hooks.rear()`), the insert path's goal
  (`core.paths["insert"].poses[-1]`, read at the transition into `insert`), the LiDAR mount in the rear-axle frame (the
  run's `lidar_mount`, yaw included).

**Still.** A scan counts as standing when the odometry at every tick from the last tick before its `first_s` to the
first tick after its `last_s` stays within 1 mm and 1 mrad of the odometry at the reference tick (below), with the
odometry continuous throughout. The loop's own still span is not used: it ends when the lift moves, and the end scan is
taken during the lift. The lift does not move the wheels; the tilt it causes is judged from the IMU (below).

**`P0`.** At the transition into `insert` (C enters it from a proven stand; A may not): the newest scan that is
standing with the transition tick's odometry as the reference and whose `last_s` is before the first tick where the
odometry left that reference by more than 1 mm or 1 mrad. Decided at that first moving tick (or at the insert's end if
none). None: `no_p0`. `p0_map_rear` is the correction's rear at the transition (the truck stood, so the odometry from the
scan to the transition is within 1 mm; that difference is still composed in, as the core does).

**End scan.** At the transition `insert -> lift` (the core's real insert end: still span confirmed, `_real_insert_end`
passed): the first scan whose `first_s` is at or after the start of that still span and that is standing with the
transition tick's odometry as the reference, decided when a tick after its `last_s` arrives. If the odometry moves
first (the extract), or no such scan starts within 2 s: `no_end_scan`. The STATE lift range over the scan is recorded.

**Tilt.** The mean accel over each scan's span (at least 10 samples, the IMU's own generation unchanged between the two),
its direction; the angle between the two directions is the tilt change passed to `observe_insertion` (as `(0, angle)`
against `(0, 0)`); over `TILT_MAX_RAD` (0.15 deg) the verdict is `unmeasured` / `tilt`, as in Isaac. No IMU, too few
samples or a generation change: the tilt is `None`, the match still runs, and the verdict is `unmeasured` with reason
`tilt_unknown` while the matched numbers are recorded (the lift's pitch could move the laser origin by more than the
20 mm trigger's margin; a verdict without it would not be one).

**Points.** As the simulator's: the valid, finite, not self-hit beams within `[range_min, limit)` turned into the laser
frame's x, y.

**The match.** `observe_insertion(p0_points, end_points, p0_odom, end_odom, arrival_odom=end_odom, p0_map_rear, goal,
mount, tilts, candidate=True, redrives=None)` -- the same function the core uses, so the verdicts are B2a's: `ok`,
`would_redrive` (with its segment), `unmeasured` (with the matcher's reason). `arrival_odom = end_odom`: the truck
stood from the end scan to the lift, unlike Isaac's tick (the odometry after the end scan is zero by the still rule).
Run in a worker process (`concurrent.futures.ProcessPoolExecutor(max_workers=1)`, spawn context) started at the run's
start with a warm-up call that imports the check and scipy, so the first insertion pays no import. The loop submits once
both scans are decided and polls `done()` each tick; a result not back 30 s after submission is `unmeasured` /
`wall_time` (the check's own `TIME_LIMIT_S` 15 s stops it before that in the normal case). A dead or broken worker is
`unmeasured` / `worker` for that insertion and the next one gets a new process. The worker is shut down with the run.

**Output.** One record row per insertion (`t: insert_depth_real`) through the loop's record: both scans whole (angles,
ranges, valid, self_hit, `first_s`, `last_s`, as `standstill_scan`), the odometry at each, the tilt and its sample
counts, the lift range over the end scan, `p0_map_rear`, the goal, the mount, the verdict and all of
`observe_insertion`'s numbers (`matched_m`, `highest_m`, `remaining_m`, `remaining_least_m`, `axis_information`,
`cpu_s`), the wall time from submission, and the mission id. A warning on the console for `would_redrive` and
`unmeasured` (`insert_depth_would_redrive` / `insert_depth_unmeasured`, the reason in its detail); `ok` is the row
only. Nothing is fed back into the core or the session's verdict.

**Option.** `config/real/autonomy.yaml` `insert_depth_check: off | observe`; the operating file's value `observe`
(record only, its work in its own process; to be confirmed by the HIL tick-timing comparison below, else `off` with the
reason). The real run reads it into the loop; the core option is not touched. A replay or HIL run takes the same key.

## 4. PRs

- **B3-1** the module alone: the scan / odometry / IMU rings, `P0` and end-scan selection, the tilt, the points, the
  worker (submit, poll, timeout, a broken worker), the row. Unit tests on synthetic layer scans: a standing pair gives
  the row with the matched travel; `P0` absent when the truck moved through every scan; the end scan taken during a lift
  with the wheels still; the odometry moving 2 mm inside a scan rejects it; a tilt of 0.3 deg -> `tilt`; no IMU ->
  `tilt_unknown`; the worker timed out and killed; a worker that raises. A replay of the 24 recorded Isaac P0 / end pairs
  through the module's worker against the core's numbers (the same function: equal to the bit).
- **B3-2** the wiring: the loop's offers, the transitions, the polling, the warning, the option and the record; HIL with
  the check `observe` against `off` on the same C mission: the same commands and phases tick by tick, the tick time's
  p99 and maximum within the HIL's spread, the row present with both scans; the full real-loop test files that touch
  insert end and the record. Codex 1-3 rounds each.

## 5. Not in it

A re-drive or any change to the lift (B3b, on the hardware day's records). The obstacle and pocket checks. A wrong goal
in the world (the pallet's pose at registration: the check measures travel to the planned goal, as in Isaac).

## 6. Self-review

(Codex plan review to follow.)
