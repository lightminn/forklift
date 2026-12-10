# B3 -- the insert-depth check on the real truck, observe only

Lead 2026-12-11 (item 3 of the hardware-day preparation order): the real loop runs stage B's check with the truck's own
A2M12 scans and records it; nothing about the motion changes. Stage B and its Isaac results:
`docs/plans/2026-12-10-insert-depth-lidar-check.md` (B1 core, B2a observe, B2c cost, B2b re-drive). Status: plan,
Codex plan review 1 taken in (section 6).

## 1. What it is for

The check measures the truck's travel along the insert from two standing LiDAR scans (`P0` before the insert, the end
scan after it) and compares it with the distance to the planned goal. In Isaac it saw the S3 shortfall within 2.3 mm of
the truth. On the truck nobody knows yet how it reads real A2M12 scans (noise, reflections, the 0.25 mm quantisation,
people in the hall), how often it is `unmeasured`, or what it costs on the Jetson inside a running mission. B3 records
that, with both raw scans kept so that every insertion can be judged again offline, beside an independent tape
measurement of the forks' depth. Whether to re-drive on the truck (B3b) is decided later on these records.

## 2. Ruled out

- **The core's own B2a path.** `core._insert_depth_p0` / `_insert_depth_end` run `observe_insertion` synchronously at
  the arrival tick (0.08-0.2 s on ws1 and the laptop, the first call in a process about 2 s with scipy's import); the
  real tick waits from 30 ms and takes the emergency path past 60 ms. The core option stays `off` on the real truck
  (the real assembly never sets it), and the hook `insert_depth_last_scan` stays unimplemented there.
- **A thread in the loop's process.** The check is about 48 small matches in Python (leave-outs) that hold the
  interpreter most of the time; a separate process keeps the tick's timing and a crash in the check out of the loop.
- **An end scan taken during the lift as the verdict's input** (Codex plan review 1 P2-1). At the insert end the core
  lifts on the tick its still span is confirmed and the lift ramp can start in that tick; the forks and the load move
  and occlude, and an IMU mean over the scan cannot rule that out. The verdict uses only a scan wholly before the lift;
  a standing scan during the lift is kept and matched as a diagnostic pair, never the verdict.
- **Holding the lift for a scan.** Observe must not change timing; the pre-lift scan is often absent, and that is
  recorded (`no_end_scan_before_lift`).

## 3. Design

New module `src/forklift_core/live/insert_depth_real.py` (no loop imports) and a small wiring in the loop. Every call
from the loop is inside a `try`; nothing raises into the tick.

**Inputs the loop offers:**
- every layer scan the run's scan feed takes (`real_run.scan_feed`, beside `standstill.offer`): `first_s` / `last_s`
  (already widened by the stamp uncertainty: the earliest first beam and the latest last beam), angles, ranges,
  `valid`, `self_hit`, `limit_m`, and the layer's `range_min`;
- every odometry history entry (`loop.odom_listeners`: `(lo_s, hi_s, pose, continuous, included, speed_ok, yaw_ok)`
  per STATE, the loop's own `odom_entry`) with the loop's `odom_gen`;
- the scan source's boundaries (`loop.scan_boundary`: a feed generation change) and the IMU's generation;
- every IMU accel interval the loop takes (`_pull_imu`, beside `imu_watch.add_interval`), kept about 10 s;
- each tick: core time, the core's new phase transitions (`state["transitions"]` since the last look), the mission
  id, `core.commands.mission_gen`; at the transition into `insert` the applied correction's rear (`core.hooks.rear()`),
  the insert path's goal (`core.paths["insert"].poses[-1]`) and the arrival record at the insert's end (the core's
  `insert_end_off_target`, C's `insert_end_fit`, the end reason);
- the LiDAR mount in the rear-axle frame (the run's `lidar_mount`, yaw included).

**Still over a scan** (Codex P2-2: a tick's pose is the last STATE read, not the whole beam window). A scan is standing
against a reference odometry pose when the history holds an entry ending at or before its `first_s` and one starting at
or after its `last_s`, every entry from the one to the other is continuous, included and within 1 mm and 1 mrad of the
reference pose, and `odom_gen` and the scan's feed generation did not change between them. Its odometry is that pose.

**`P0`.** The insertion starts at the transition into `insert`. `P0` is the newest scan that is standing against the
odometry at the transition and whose standing run reaches the transition (the last entry before the transition is in
that run), decided at the first entry that leaves the reference (or at the insert's end). C enters `insert` from a
proven stand, so a `P0` is usual there; A's approach has no stand before the insert, and `no_p0` is the normal result
(the endpoint branch's 1 s stand gives one when it applies). `p0_map_rear` is the correction's rear at the transition
composed with the odometry from the transition back to `P0` (zero within 1 mm by the rule, still composed).

**End scan (the verdict's).** At the transition `insert -> lift`: the newest scan standing against the odometry at the
transition whose `first_s` is at or after the start of that stand (the first entry of the run that reaches the
transition) and whose `last_s` is at or before the transition tick. None: `no_end_scan_before_lift` (the verdict is
`unmeasured`). The odometry at the end scan and at the transition are passed separately (`end_odom`, `arrival_odom`).

**End scan (diagnostic).** Also the first scan after the transition that is standing against the same reference
(during the lift, wheels still), decided when it is whole or the odometry leaves; its match is recorded as
`during_lift` with the STATE lift range and the IMU tilt change over it, so that the hardware day can compare it with
the tape. It never sets the verdict or a warning.

**Tilt.** The mean accel over each scan's span (at least 10 samples, the IMU generation unchanged from `P0` to the end
scan); the angle between the two directions goes to `observe_insertion` as `(0, angle)` against `(0, 0)`; over
`TILT_MAX_RAD` (0.15 deg): `unmeasured` / `tilt`. No IMU, too few samples or a generation change: the match still runs
and is recorded, the verdict is `unmeasured` / `tilt_unknown`. The D435i sits on the carriage (`config/real/depth.yaml`),
not on the body: the lift moves it; before the lift (the verdict's pair) it moves with the body. Recorded as an
assumption to check on the day (the accel at P0 and the end scan against the body's level).

**Points.** As the simulator's: the valid, finite, not self-hit beams within `[range_min, limit)` turned into the laser
frame's x, y.

**Who is a candidate, and the population** (Codex P2-6). Every entry into `insert` gets one row, whatever ends it: the
lift (with the insert-end record: on the path end within the tracker's tolerance, or `insert_end_off_target` -- A and C
lift on a warning), a refusal before the lift (`insert_end:<reason>`, C's `insert_end_fit`), a cancel, the run's end.
The match runs only for a lift; `candidate` is True only for a lift on the path end without `insert_end_off_target`,
and only there can the verdict read `would_redrive` (B2's rule); other lifts are matched and recorded with
`not_candidate`.

**The match.** `observe_insertion(...)`, the core's own function, so the verdicts and numbers are B2a's. In a worker
process (`concurrent.futures.ProcessPoolExecutor(max_workers=1)`, spawn context):
- started when the run's sources are up, before any ARM, with a warm-up call (imports the check and scipy, one small
  match); its result (scipy's search path, the time) is in the run's header row. Not warm by the first insertion:
  observe is off for the run with one warning (`insert_depth_worker_not_ready`);
- one job at a time; a second insertion while one runs is recorded `unmeasured` / `busy` (its raw scans kept);
- the loop submits once the verdict's pair (and the diagnostic scan, or its absence) is decided and looks at `done()`
  each tick; a result not back 30 s after submission is `unmeasured` / `wall_time`, and a dead or broken worker
  `unmeasured` / `worker`: in both cases observe is off for the rest of the run (no new process during a mission);
- at the run's end, after the existing DISARM confirmation and device release, the worker is terminated and joined with
  a 2 s bound (`shutdown(wait=False, cancel_futures=True)` then the process killed); a job still running is recorded
  `pending_at_close` with its raw scans.

**Rows and their owner** (Codex P2-5). At the insertion's start the row takes the run id, the mission id, the
mission generation and an insertion serial; a late result is written to that row, never to the mission running when it
arrives. A warning (`insert_depth_would_redrive`, `insert_depth_unmeasured`) is raised only if the same mission and
generation are still current, else the row alone. Each insertion ends with exactly one final row (the verdict, or
`busy`, `wall_time`, `worker`, `pending_at_close`, `cancelled`).

**Record** (P3). The worker writes the raw data -- both scans unrounded with their angles, `valid`, `self_hit`,
`limit_m`, `range_min`, times and generations, the odometry entries and IMU intervals used, the mount, goal and
`p0_map_rear`, the settings and the code's git revision -- to `insert_depth/<run>_<serial>.npz` in the run folder (off
the tick, any size), and returns the summary that goes into the loop's record as one `insert_depth_real` row (well under
the record's 8 KiB): ids, stamps, reasons, verdict, `matched_m`, `highest_m`, `remaining_m`, `remaining_least_m`,
`axis_information`, `cpu_s`, wall time, tilt, lift range, the diagnostic pair's numbers, the npz's name and hash.
`tools/insert_depth_rerun.py NPZ` runs `observe_insertion` again from the file.

**Option.** `config/real/autonomy.yaml` `insert_depth_check: off | observe`, the operating file's value **`off`**
(Codex P2-4: a C HIL comparison does not raise a default; synthetic HIL scans are instantaneous and cannot meet the
IMU condition). It is switched on for the hardware day's insertions by the lead; the default rises only with C14
evidence recorded with the mode on (no missed ticks, STATE freshness, the 25 ms send gate, the layer's close, the DISARM
confirmation) on the same Jetson. A replay or HIL run takes the same key.

**Truth on the day** (Codex P2-6). A new order-sheet row: for each autonomous insertion with the option on, with the
truck standing before the lift (or after the lowering), the forks' depth into the pockets by tape at both forks, and the
rear axle's travel along the insert by tape between two floor marks, written with the run folder and the insertion
serial the console shows. Without that, B3's verdicts cannot be graded and B3b is not decided on them.

## 4. PRs

- **B3-1** the module alone: the rings, the stillness rule on history entries, `P0` / end / diagnostic selection, the
  tilt, the points, the population, the worker (warm-up, busy, timeout, a broken worker, close), the rows' ownership,
  the npz and the rerun tool. Unit tests on synthetic layer scans and entries: a standing pair gives the row with the
  matched travel; `P0` absent when every scan overlaps motion; an entry 2 mm off inside a scan's window rejects it;
  a scan whose window ends after the lift transition is never the verdict's (diagnostic only); a feed or odometry
  generation change between the two; tilt 0.3 deg -> `tilt`; no IMU -> `tilt_unknown`; a late result after the next
  mission began goes to its own row without a warning; timeout and a raising worker turn observe off; close with a job
  running -> `pending_at_close`; the rerun tool reproduces the row from the npz. The 24 recorded Isaac P0 / end pairs
  through the module's worker equal the core's numbers except `cpu_s` and wall time.
- **B3-2** the wiring (listeners, transitions, polling, warnings, option, record, the order-sheet row), with HIL: the
  check `observe` against `off` on the same C mission -- the same commands and phases tick by tick, the tick time within
  the HIL's spread, a row per insertion (in HIL the verdict is mostly `tilt_unknown` or `no_end_scan_before_lift`; the
  wiring, not the accuracy, is what HIL shows); the real-loop test files that touch insert end, warnings and the record.
  Codex 1-3 rounds each.

## 5. Not in it

A re-drive or any change to the lift (B3b, on the hardware day's records with the tape). The obstacle and pocket checks.
A wrong goal in the world (the pallet's pose at registration: the check measures travel to the planned goal, as in
Isaac). Raising the default to `observe` (C14 with the mode on).

## 6. Self-review

- Codex plan review 1 (2026-12-11): no P1, six P2, one P3, all taken:
  - P2-1: the end scan during the lift (forks, load, occlusion; an IMU mean cannot rule them out; the D435i is on the
    carriage). Taken: the verdict only from a scan wholly between the stand's start and the lift transition, else
    `no_end_scan_before_lift`; the lift-time scan matched as a recorded diagnostic.
  - P2-2: a tick's pose does not prove stillness over a beam window, and `P0` was not tied to the stand into the insert.
    Taken: the STATE history entries with their intervals over the whole widened window, the same odometry and scan
    generations, `P0`'s run reaching the transition, `end_odom` and `arrival_odom` passed apart; `no_p0` normal for A.
  - P2-3: the worker's start, respawn, timeout and shutdown inside the control path. Taken: warmed before ARM, one job,
    observe off after a timeout or a dead worker, terminated after DISARM and release with a bound.
  - P2-4: a C HIL comparison does not justify `observe` as the operating default. Taken: `off`, raised only with C14
    evidence recorded with the mode on.
  - P2-5: a late result attributed to the next mission or lost at close. Taken: ids fixed at the insertion's start,
    warnings only for the same mission and generation, one final row per insertion, `pending_at_close`.
  - P2-6: the population and an independent truth. Taken: one row per insertion entry with its end reason, `candidate`
    only for a lift on the path end, the tape row on the order sheet.
  - P3: the record's size and the rerun path. Taken: the raw data in an npz written by the worker, a small summary row,
    `tools/insert_depth_rerun.py`, the Isaac equality without the time fields.
