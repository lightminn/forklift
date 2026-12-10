# Jetson compute cost: SLAM window 0.5 / 0.8 and the insert-depth check (2026-12-11)

- Asked by: the lead, 2026-12-11 (real-truck preparation, item 1: "one tool, with its order-sheet row").
- What it measures, on the truck's Jetson against ws1 on identical input:
  - slam_toolbox's **mapping** cost per keyframe at `correlation_search_space_dimension` 0.5 and 0.8, on a recorded
    Isaac run -- the correlation search's cost ratio and its absolute time on that computer;
  - the insert-depth check's time (`docs/plans/2026-12-10-insert-depth-lidar-check.md`, B2c: 0.14-0.19 s a check on
    the laptop with scipy's tree, 8-11 s with the brute force, refused past 15 s of wall time; scipy is not a declared
    dependency, so the Jetson may run the brute force).
- What it does **not** decide (Codex plan review 1 P1): whether the real truck can localize at 0.8 (the SLAM window
  plan's PR-3). The real truck localizes on a survey bundle through `real_slam_bridge` with its own params, and the
  A2M12 in Standard mode gives about 397 independent samples a turn at 10 Hz against the replay's 1600 beams; mapping
  time on Isaac scans is not a bound on that. PR-3 measures localization on the same survey bundle with recorded A2M12
  scans at both windows, once a real survey bundle exists.
- A measurement only: no default, limit or operating path changes; the numbers go to the lead.

## 1. Tool

`tools/hwday/jetson_compute_cost.sh` (laptop), in the frame of `tools/hwday/jetson_gpu_count.sh`:

- `prep` (with ws1 reachable, any day before): copies the one replay record into the laptop's
  `$HW_OUT/cost_inputs/` with its sha256 list (the ws1 path is fixed in the script);
- `run`: a clean origin/main checkout, the Jetson's hostname, then **before anything is stopped** the preflight on the
  Jetson -- docker answers, the arm64 image's ID is `deploy/ros2/scan_image_base.txt`'s, `.venv/bin/python` imports
  `forklift_core` from the synced tree, the inputs match the sha256 list after the copy, two online CPUs to pin; then
  the console hub (`forklift-console`) is stopped for the measurement and started again on every exit
  (`LEAD_STEPS=7 jetson_lead_morning.sh`, its port check). A teleop or bench console started by hand, or
  `forklift-bench-console` active, stops the run before anything is stopped. The A2M12 scan service is left running
  (it is the truck's normal load) and its state recorded;
- `jsync`, then the Jetson's copies of the sources the steps import hashed against `git show HEAD:<path>`;
- results copied back to `$HW_OUT/compute_cost_<time>/`; exit 0 when every step ran and wrote its numbers (a check
  that ran past its time limit is a result, not a failure).

It needs the Jetson powered and the truck idle, not the truck driving: the row can run at the end of the day.

## 2. Steps on the Jetson

Each step records beside its numbers: `nvpmodel -q`, the thermal zones' temperatures, each core's current frequency
and the load average, before and after.

1. **Insert-depth check.** `tools/insert_depth_bench.py tests/fixtures/insert_depth/b2a_s3_s40.npz --draws 5` in the
   Jetson's `.venv`, in a fresh process. The fixture is the P0 and end scans (1600 beams each) and the odometry travel
   of B2a's S3 seed 40, the B2c profile's input (14 kB). Out: the neighbour search that ran (scipy's tree or the brute
   force) and scipy's version or its import error; the first call's wall time including the import; per draw (the
   run's range noise, N(0, 0.02 m), seeds 0-4) `measure_insertion`'s wall and process time, its status, reason and
   matched travel; whether the 15 s limit was reached. The fixture's header holds the same draws' results on ws1; a
   draw that differs is flagged in the output (not a step failure).
2. **SLAM mapping replay, 0.5 and 0.8.** `deploy/slurm/slam_cost_replay.sbatch` run with bash (no Slurm, so no wall
   budget), under `taskset -c <two cpus>` (slam_toolbox and the bridge on the first, the driver on the second, as on
   ws1), on one record, in the order 0.5, 0.8, 0.8, 0.5:
   - the record: the Isaac riib run `test_runs/slam_window_pr2/clean_line2_s39_w0.5/run` (`slam_records.json`, 2363
     scans over 236 s, and `slam_log.npz`), lockstep (`slam_remap_drive.py --noise-seed 39`);
   - params: the online YAML as is (0.5) and with `correlation_search_space_dimension=0.8` through the script's own
     `SETS` (the same values as PR-2's `slam_toolbox_isaac_online_mapping.yaml`, by its unit test);
   - the sparse-scan gate at 150 in both, as in PR-2's runs (Codex review 1 P2): `slam_cost_replay.sbatch` passes
     `SPARSE_MIN_RETURNS` to the container and `slam_cost_container.sh` gives it to the bridge as
     `sparse_min_returns` (unset: the bridge's own default, every other caller unchanged);
   - `SLAM_IMAGE` the arm64 tag, `VENV_PY` the Jetson's `.venv/bin/python`, a short output path (the socket).
   The numbers: `slam_cost_summary.py`'s keyframe `slam_wall_s` (mean, maximum, tail mean), the keyframe count, and
   the processed scan ids compared across the four replays and with ws1's (the same ids, else the cost compares
   different work). `slam_wall_s` is the bridge's own time from the decoded scan to the reply (Codex review 1 P2): a
   cost, not the live latency. The real link's limits are a reply older than 0.25 s from the scan's first beam
   (`real_slam_source`) and 1.0 s for the reply; this replay does not measure that delay.

The ws1 reference: the same four replays (`sbatch`, 2 CPUs, the same CPU split) and the same bench, before the PR,
their numbers in section 5. The day reads its numbers as ratios against ws1 on the same input.

## 3. Order-sheet row

`docs/plans/2026-12-09-truck-day-order-sheet.md`, after ⑨a: **⑨b** Jetson compute cost (truck idle, end of the day
is fine) -- laptop, the day before `HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh prep`, on the day
`HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh run` -- pass: exit 0 and the results copied back (numbers to
the lead; no performance pass or fail).

## 4. Tests

- `insert_depth_bench.py`: the fixture loads and its header's draws are reproduced (laptop, the tree); with scipy's
  import blocked it reports the brute force; a time-limited draw is a result; the output's keys.
- The container: `SLAM_SPARSE_MIN_RETURNS` / `SPARSE_MIN_RETURNS` reach the bridge's argument line, unset adds
  nothing.
- The shell: `bash -n`; `prep` / `run` argument refusals; the SETS line sets the window and nothing else (the YAML
  written by the script against the mapping YAML, key by key).

## 5. Results

**ws1 reference** (2026-12-11, AMD Ryzen 9 7900X, snapshot `jc_c36ec196d`, jobs 27366-27369 one after another on an
otherwise empty queue; `test_runs/jetson_cost_ref/`, the table `tools/hwday/compute_cost_ws1_reference.json`):

| Replay | Window | Keyframes | Mean `slam_wall_s` | Max | Last tenth mean |
|---|---|---|---|---|---|
| r1 | 0.5 | 148 | 0.0341 s | 0.0842 s | 0.0393 s |
| r2 | 0.8 | 148 | 0.0665 s | 0.1535 s | 0.0729 s |
| r3 | 0.8 | 148 | 0.0660 s | 0.1522 s | 0.0725 s |
| r4 | 0.5 | 148 | 0.0348 s | 0.0961 s | 0.0405 s |

The four processed the same 148 scans (out of 2363 sent; the bridge's records carry each scan's valid returns, the gate
at 150 on); 0.8 / 0.5: mean x1.92, max x1.70. Each replay took about 9 s of driving. The Jetson's numbers are read as
ratios against these on the day.

The insert-depth bench on the laptop (scipy 1.17.1, the tree; the fixture's reference written there): 0.13-0.22 s a
check over the five draws, the first call 0.42 s with its imports, every draw `measured ok` at 0.3917-0.3931 m.

## 6. Self-review

- Codex plan review 1 (2026-12-11), one P1, four P2:
  - P1: mapping time does not bound the real localization cost (survey bundle, real bridge, A2M12 Standard ~397
    samples). Taken: the tool's claim narrowed above; PR-3 measures localization on a real bundle with A2M12 scans.
  - P2: the replay ran without PR-2's sparse gate. Taken: passed through at 150; the processed scan ids compared.
  - P2: `slam_wall_s` is the bridge's internal time, not the live delay, and the cited deadline was Isaac's. Taken:
    stated as a cost; the real link's 0.25 s and 1.0 s named; the delay is not claimed.
  - P2: the insert-depth bench must keep the search path, the wall time with the import and a time-limited draw as a
    result. Taken.
  - P2: pinning alone does not remove CPU contention. Taken: the A-B-B-A order, power mode, temperatures, clocks and
    load recorded, the scan service's state recorded; ws1 run the same way. One record instead of two keeps the
    Jetson part near half an hour (estimate until ws1's times are in).
  - P3: explicit CPUs, `VENV_PY` the interpreter, the preflight before the hub is stopped, a short socket path,
    hashed inputs, the bench console checked and the hub's restart checked. Taken.
- Codex implementation review 1 (2026-12-11), one P1, five P2:
  - P1: the hub was stopped from the laptop and restarted only by the laptop's exit trap over a new ssh; a dropped link
    left it off, and an unreadable first state let the stop go ahead without a restore. Taken: the measurement runs on
    the Jetson as its own transient user unit (`forklift-ccost`) that stops the hub and starts it again on every exit
    (a failed step, TERM); the laptop waits on its status file and never restarts the hub while the job runs; the state
    must read as one of active / inactive / failed (else not run). Tests run the job script with a stub `systemctl`.
  - P2: a restart returns the hub to its start mode. Taken: the hub's mode (`GET /hub/status`) must equal its start mode
    and not be switching, else not run; after the job the mode is compared and `LEAD_STEPS=7` runs only if it differs.
  - P2: the table passed other inputs or settings with the same scan ids. Taken: the ws1 reference carries the two input
    files' hashes (`--inputs`), each replay's `slam.yaml` must be the online YAML with only the window's line changed as
    SETS asked, and every replay and the reference must run the same gate.
  - P2: the bench warmed scipy and the first reference before its timer. Taken: nothing imported or built before the
    first timed check; the search path is read from what it imported. The fixture is one synthetic scan pair: its
    numbers are the match's cost on that pair; the truck's whole-check time on A2M12 scans comes from B3's own record.
  - P2: `COST_CPUS=4,4` passed. Taken: two different CPUs, both in the affinity `taskset` gives.
  - P2: a broken copy back could still print `DONE`. Taken: the copy's exit status and both JSON files parsing are
    part of `DONE`; `collect <stamp>` copies a run whose wait ended first.
- Codex implementation review 2 (2026-12-11), one P1, three P2, one P3:
  - P1: a failed restart was recorded beside `JOB_EXIT 0`. Taken: the job waits up to 90 s for the hub to answer in its
    earlier mode with its backend listening; otherwise `hub_after failed ...` and `JOB_EXIT 4`, and `collect` refuses
    `DONE` on any `hub_after` that is not `ok`.
  - P2: the kernel writes the default CPUs as `4-5`, which the look-up refused. Taken: ranges expanded.
  - P2: `jetson_lib.sh`'s `-e` and `pipefail` turned the exit trap's inactive unit into a failure after `DONE`. Taken:
    both off after sourcing, every step checks its own result (the job's start too), the trap keeps the exit code.
  - P2: the operator could switch the hub's mode between the laptop's look and the stop. Taken: the job reads the mode
    again just before the stop and leaves the hub as it is if it changed.
  - P3: the reference carries the online YAML's hash; a different one is `SETTINGS DIFFER`. Taken.
- Codex implementation review 3 (2026-12-11, the PR's last): no new P1, three P2, taken without a fourth round:
  the laptop never restarts the hub (it reports the hub's state and names `LEAD_STEPS=7` when it is not as before --
  restarting it overturned the job's refusal to stop a hub switched since the look); a failed `jsync` stops the run
  before the preflight; an unconfirmed start looks for the job's status and unit and points at `collect <stamp>`
  instead of saying nothing ran.
