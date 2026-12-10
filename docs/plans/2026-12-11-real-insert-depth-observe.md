# B3 -- the insert-depth check on the real truck, observe only

Lead 2026-12-11 (item 3 of the hardware-day preparation order): the real loop runs stage B's check with the truck's own
A2M12 scans and records it; nothing about the motion changes. Stage B and its Isaac results:
`docs/plans/2026-12-10-insert-depth-lidar-check.md` (B1 core, B2a observe, B2c cost, B2b re-drive). Status: B3-1 (the module, #909) done, Codex plan reviews 1-3 and B3-1 implementation reviews 1-3 taken in
(section 6); B3-2 (the wiring, the runner argument, the order-sheet row ⑩) in review.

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
  a standing scan during the lift is kept for an offline diagnostic match, never the verdict.
- **Holding the lift for a scan.** Observe must not change timing; the pre-lift scan is often absent, and that is
  recorded (`no_end_scan_before_lift`).

## 3. Design

New module `src/forklift_core/live/insert_depth_real.py` (no loop imports) and a small wiring in the loop. Every call
from the loop is inside a `try`; nothing raises into the tick.

**Inputs the loop offers:**
- every layer scan the run's scan feed takes (`real_run.scan_feed`, beside `standstill.offer`): `first_s` / `last_s`
  (already widened by the stamp uncertainty: the earliest first beam and the latest last beam), angles, ranges,
  `valid`, `self_hit`, `limit_m`, and the layer's `range_min`;
- every STATE's odometry history entry (the loop's own `odom_entry`: `(lo_s, hi_s, pose, continuous, included,
  speed_ok, yaw_ok)`) with that STATE's `lift_m`, the loop's `odom_gen` and its `settled` flag -- the STATE was
  measured on the MCU's clock after `_motion_mcu_until` (every movable frame's MCU deadline) while the port had no
  movable command outstanding (`port.outstanding(now)` settled), the evidence `_still()` builds its stand on -- from
  `_odom_entry` (one call beside the existing `odom_listeners`, which keep their one-argument form);
- the scan source's boundary counter (the operating `scan_events` count raised before a scan is handed on; a replay
  passes its source generation with the scan, which 7r today hands only to SLAM -- B3-2 adds it) and the IMU's
  generation;
- every IMU accel interval the loop takes (`_pull_imu`, beside `imu_watch.add_interval`), kept about 10 s;
- each tick, after the send and before `_collect()` (where `_standstill_tick` looks): core time, the core's new phase
  transitions (`state["transitions"]` since the last look, each checked against the phase the core actually reached
  that tick, since the row is appended before `ms.phase` changes), the mission id, `core.commands.mission_gen`; at the transition into `insert` the applied correction's rear (`core.hooks.rear()`),
  the insert path's goal (`core.paths["insert"].poses[-1]`) and the arrival record at the insert's end (the core's
  `insert_end_off_target`, C's `insert_end_fit`, the end reason);
- the LiDAR mount in the rear-axle frame (the run's `lidar_mount`, yaw included).

**Still over a scan** (Codex P2-2: a tick's pose is the last STATE read, not the whole beam window; review 2 P2-1: a
constant rear axle does not hold the forks). A scan is standing when the history holds an entry ending at or before its
`first_s` and one starting at or after its `last_s`, and every entry from the one to the other is **settled** (review 3
P2: the commands' effect over before anything else -- a 0.8 mm creep or the last 2 mm of a lift ramp passes the
tolerances alone), continuous and included, every one has a finite `lift_m` within `LIFT_STILL_M` (2 mm, the STATE's lift resolution and its noise) of
the first one's, every pose is within 1 mm and 1 mrad of the first one's, and `odom_gen`, the scan's boundary counter
and the IMU generation did not change between them. The tolerances are checks on top of the settled
evidence, never a replacement for it; A without a settled stand before the insert is `no_p0`. **Its odometry** (review 2 P2-3) is the pose interpolated at the
scan's middle `(first_s + last_s) / 2` from the two entries around it (by their interval midpoints, as `place_scan`
does at the first beam), not a reference pose; so `end_odom`, `arrival_odom` and `p0_map_rear` carry the real sub-mm
differences.

**Deciding late** (review 2 P2-2: the scan feed runs in `_head()` before `core.arrive()`, so a scan whose window ends
before a transition, and the STATE after it, can arrive on later ticks). At a transition the observer fixes only the
time, the odometry pose, the lift, the goal and the generations; it decides each scan once its data are in, within a
collection deadline of `COLLECT_S` (1.0 s: two A2M12 scan periods, the STATE delay bound and margin) after the bound it
waits for, and the choice is by acquisition time, never by arrival.

**`P0`.** The insertion starts at the transition into `insert`. `P0` is the newest standing scan whose
`last_s` is at or before the transition and whose stand runs to the transition (every entry up to the last one ending
by the transition), decided `COLLECT_S` after the transition: only data from before the transition count, and STATEs
arrive in order, so by then every entry and scan it can use is in (B3-1: simpler than a bound at the first moving
STATE, same selection). C enters `insert` from a
proven stand, so a `P0` is usual there; A's approach has no stand before the insert, and `no_p0` is the normal result
(the endpoint branch's 1 s stand gives one when it applies). `p0_map_rear` is the correction's rear at the transition
composed with the odometry from the transition back to `P0`'s pose (sub-mm by the rule, still composed).

**End scan (the verdict's).** At the transition `insert -> lift`: the newest standing scan whose `first_s` is at or
after the start of the stand that runs to the transition and whose `last_s` is at or before the transition's time,
decided `COLLECT_S` after the transition. None: `no_end_scan_before_lift` (the verdict is `unmeasured`). The end scan's
pose and the transition's pose are passed apart (`end_odom`, `arrival_odom`).

**End scan (diagnostic).** Also the first scan wholly after the transition whose window is covered by continuous,
included entries within 1 mm and 1 mrad of the transition's pose with the generations unchanged (during the lift:
neither `settled` nor the lift's tolerance applies, since the lift is moving), with its own deadline of 3 s.
It is **never matched online** (review 3 P2: a stalled diagnostic match in the verdict's job would turn the verdict into
`wall_time`): its raw scan, its pose, the STATE lift range, its tilt against `P0` and `P0` itself go into
`<run>_<serial>_lift.npz`, which `tools/insert_depth_rerun.py` matches offline on its own. It never sets the verdict or a warning.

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
- the loop submits once the verdict's pair is decided (`P0` and the end scan, or the reason one is missing) and looks
  at `done()`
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

**Files.** Save-only files (a pair while another match runs or across a generation change, the during-lift scan, a
`P0` without an end scan) are written by a saver thread of their own, never by the match worker, so a file never holds
or turns off a verdict (B3-1 impl review 1 P2-5); a failed write is an `npz_error` field, never the verdict. A change of
the odometry generation or the scan boundary between `P0` and the end scan is `unmeasured` / `generation_change`; an
IMU generation change only makes the tilt unknown (review 1 P2-2). Among qualifying scans the verdict's is the one with
the latest `last_s` and the during-lift one the earliest `first_s`, never by arrival order (review 1 P2-4). The
worker's readiness is fixed at each insertion's start (review 1 P2-6), the wall time judged on the job's completion
time, and a result already back is taken before the close.

**Record** (P3). The worker writes the raw data -- both scans unrounded with their angles, `valid`, `self_hit`,
`limit_m`, `range_min`, times and generations, the odometry entries and IMU intervals used, the mount, goal and
`p0_map_rear`, the settings and the code's git revision -- to `insert_depth/<run>_<serial>.npz` in the run folder (off
the tick, any size), and returns the summary that goes into the loop's record as one `insert_depth_real` row (well under
the record's 8 KiB): ids, stamps, reasons, verdict, `matched_m`, `highest_m`, `remaining_m`, `remaining_least_m`,
`axis_information`, `cpu_s`, wall time, tilt, lift range, whether a during-lift scan was kept, the npz's name and hash.
`tools/insert_depth_rerun.py NPZ` runs `observe_insertion` again from the file.

**Option.** The runner argument `--insert-depth-check off | observe`, default **`off`**, recorded in the run's header
(`insert_depth_check`); `observe` puts the npz files under `--out-dir/insert_depth/`. It is an argument, not an
`autonomy.yaml` key (B3-2): the precondition records bind the hashed files, and switching the check on the hardware
day must not change one (Codex P2-4: a C HIL comparison does not raise a default; synthetic HIL scans are
instantaneous and cannot meet the IMU condition). It is switched on for the hardware day's insertions (order sheet ⑩); the default rises only with C14
evidence on the same Jetson in which matching jobs actually ran beside the control ticks (review 2 P2-5: a warm-up
failure or no end scan leaves zero matches and C14 would still pass) -- at least one job's start-to-result span inside
the C14 window with the ticks there passing (no missed ticks, STATE freshness, the 25 ms send gate, the layer's close,
the DISARM confirmation), and the job's scipy search path recorded. A HIL run takes the same argument.

**Truth on the day** (Codex P2-6; review 2 P2-4: after the lift, the reversing and the transport the pallet may have
slid on the forks, which is one of the things B3b is about). A new order-sheet row: before each autonomous insertion
with the option on, a floor mark at the rear axle and a tape mark on the pallet's side; a phone on a stand filming the side
(the pallet's mark against a scale taped to a fork, the axle against a floor scale) through the insertion -- the lift
starts on the tick the stand is confirmed and does not wait, so the truth is the video's last frame before the forks
rise; the axle's travel and the forks' depth are read from that frame and the first frame of the insertion, written with the run folder and the insertion's serial (the row's `serial`: the run's first insertion is 1). A measurement after the lowering is
written as a separate field (`depth_after_lower`), never as the insertion's truth. An insertion without the pre-lift
frame is left out of the depth accuracy.

## 4. PRs

- **B3-1** the module alone: the rings, the stillness rule on history entries, `P0` / end / diagnostic selection, the
  tilt, the points, the population, the worker (warm-up, busy, timeout, a broken worker, close), the rows' ownership,
  the npz and the rerun tool. Unit tests on synthetic layer scans and entries: a standing pair gives the row with the
  matched travel; `P0` absent when every scan overlaps motion; an entry 2 mm off inside a scan's window rejects it;
  a scan whose window ends after the lift transition is never the verdict's (diagnostic only); a feed or odometry
  generation change between the two; tilt 0.3 deg -> `tilt`; no IMU -> `tilt_unknown`; a late result after the next
  mission began goes to its own row without a warning; timeout and a raising worker turn observe off; close with a job
  running -> `pending_at_close`; the rerun tool reproduces the row from the npz. The job's numbers equal a direct `observe_insertion`
  call on the same scans except `cpu_s` and wall time (the module runs that function itself; the 24 recorded Isaac
  pairs are point sets without the layer-scan fields, so they do not pass through the module's selection).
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

- Codex B3-1 implementation review 3 (2026-12-11, the PR's last): no new P1/P2; review 2's completion-time P2 still
  open (a done callback can record a time after the bound). Taken without a fourth round: the worker returns the job's
  own duration with its result and that decides the wall time, whenever the result is looked at; tests with the clock
  only moving forward (a result made in time and looked at late is `done`, also at the close).
- Codex B3-1 implementation review 2 (2026-12-11): no P1, one P2 left from review 1 and four new, all taken: the
  verdict pair's file on the saver thread too (the worker matches only); selection newest first, stopped at the first
  stand, on array views of the history (one selection on a full ring without a stand: about 1.1 ms on the laptop, was
  32-48 ms); a result taken only with its completion time recorded; a refused save a file field after the verdict's
  row; a pool found dead at submission turns observe off for the run.
- Codex B3-1 implementation review 1 (2026-12-11): no P1, six P2, one P3, all taken: the per-beam `limit_m` in the
  filter and the npz; generations compared between `P0` and the end scan; IMU samples wholly inside the window and the
  matcher's own reason kept under `tilt_unknown`; selection by acquisition time; save-only files on a saver thread and
  the pair fixed at its deadline; readiness at the insertion's start, the wall time on completion, a result back taken
  before the close; the during-lift npz self-contained (P3).
- Codex plan review 3 (2026-12-11, the plan's last): no P1, one P2 still open and one new, both taken:
  - P2 (open from 2-1): the tolerances pass a 0.8 mm creep or the last 2 mm of a lift ramp. Taken: every STATE over
    the window must be `settled` (measured after every movable frame's MCU deadline, no movable command outstanding --
    `_still()`'s own evidence), the tolerances on top.
  - P2: the diagnostic match in the verdict's job could make the verdict `wall_time`. Taken: the during-lift scan is
    never matched online, only kept and matched by the rerun tool.
- Codex plan review 2 (2026-12-11): no P1, five P2, all taken:
  - P2-1: a constant rear axle does not prove the forks still (raised A: `raise_pick -> insert`). Taken: the stand needs
    each STATE's lift within 2 mm too, with the pose and the generations; displacement alone is never enough.
  - P2-2: deciding on the transition tick loses a pre-lift scan or STATE that arrives a tick later; the diagnostic scan
    could hold the verdict's job. Taken: the transition fixes its time and pose only, scans are decided by acquisition
    time within `COLLECT_S`; the diagnostic scan has its own deadline and never holds the verdict's submission.
  - P2-3: giving each scan the reference pose makes the odometry correction zero. Taken: each scan's pose interpolated
    at its middle from the STATE entries.
  - P2-4: a tape reading after the lowering is not the insertion's depth. Taken: the side video's last frame before the
    lift (a phone on a stand, scales on a fork and the floor) is the truth, the after-lowering value a separate field,
    no such frame no grade.
  - P2-5: C14 with the mode on can pass with zero matches. Taken: the default needs a matching job inside the C14
    window with its scipy path.
  - Notes taken: the transition snapshot after the send and before `_collect()`, checked against the phase reached;
    the operating `scan_events` counter as the scan generation; the replay passes its source generation with the scan.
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
- B3-2 implementation review 1 (Codex): P2 x5, all taken. P2-1 a STATE hook's own `port.outstanding` look moved the
  port's settled-since (a rearm refused in observe, allowed in off) and copied the DRIVE history per STATE -- the
  hook reads `_still()`'s look instead. P2-2 IMU samples the watch refused reached the tilt -- only counted ones go.
  P2-3 a failed `insert -> lift` (the row appended, the phase unchanged) ended the insertion lifted -- only a moved
  phase ends it. P2-4 a replay producer change never reached the observer -- `RealScan.source_gen` and the loop's
  change count. P2-5 `git rev-parse` inside the start-up budget -- `git_head()` reads the files. P3: the boundary was
  counted twice (the wrapper removed); the scipy warm-up result and C's `insert_end_fit` are not in the rows (left).
- B3-2 implementation review 2: P2 x3, all taken. The previous tick's look lost a stand -- the STATEs are buffered and
  judged at the tick's step; a new replay generation whose scans never reach the layer -- the source's told
  generation; a failed `raise_pick -> insert` entry opened an insertion -- the newest row whose phase never changed is
  neither a start nor an end.
- B3-2 implementation review 3: P2 x2, taken without a fourth round (the 1-3 budget). A DRIVE sent after `_still()`
  reached back over an earlier STATE -- each STATE is judged by the first look after its receipt with the MCU deadline
  known at that look; a boundary read after the tick's STATEs was missed by a lift in the same tick -- an odometry or
  scan boundary after the last STATE is offered as a zero-length unsettled entry (an IMU-only change adds none).
- HIL (ws1): observe against off on S10-A: the same phases and end, tick interval p95 0.02001 s both, one final row
  (`no_p0`, as written for A). The C mission on the rig: P0 from the proven stand, the end scan, the pair matched
  (0.45 m odometry; the rig's box outline gives too little axis information for a verdict, and it has no IMU).
