# Jetson compute cost: SLAM window 0.5 / 0.8 and the insert-depth check (2026-12-11)

- Asked by: the lead, 2026-12-11 (real-truck preparation, item 1: "one tool, with its order-sheet row").
- Why: two later decisions need Jetson numbers, not ws1 numbers scaled by a guess.
  - The SLAM window plan's PR-3 (`docs/plans/2026-12-10-slam-window-08.md` 5) needs slam_toolbox's keyframe cost at
    0.8 against 0.5 on the truck's computer. The report's x3-4 figure was an estimate.
  - The insert-depth check (`docs/plans/2026-12-10-insert-depth-lidar-check.md`, B2c) costs 0.14-0.19 s a check on the
    laptop with scipy's tree, 8-11 s with the brute force. The check refuses past 15 s, and scipy is not a declared
    dependency, so the Jetson may fall back to the brute force.
- What it is: a measurement only. No default, limit or operating path changes; the numbers go to the lead.

## 1. Tool

`tools/hwday/jetson_compute_cost.sh` (laptop), in the frame of `tools/hwday/jetson_gpu_count.sh`:

- a clean origin/main checkout, the Jetson's hostname, the console hub stopped for the measurement and started again
  on every exit (a console started by hand stops the run);
- `jsync`, then the Jetson's copies of the sources the steps import hashed against `git show HEAD:<path>`;
- results copied back to `$HW_OUT/compute_cost_<time>/`; exit 0 only when every step ran and wrote its numbers.

`prep` (laptop, before the day, with ws1 reachable) copies the replay inputs into the laptop's `$HW_OUT/cost_inputs/`
with a sha256 list; `run` checks them against that list and ships them to the Jetson.

## 2. Steps on the Jetson

1. **Insert-depth check.** `tools/insert_depth_bench.py tests/fixtures/insert_depth/b2a_s3_s40.npz --draws 5` in the
   Jetson's `.venv`. The fixture is the P0 and end scans (1600 beams each) and the odometry travel of B2a's S3 seed 40,
   the B2c profile's input (14 kB). Per draw (the run's range noise, N(0, 0.02 m), seeds 0-4): `measure_insertion`'s
   process and wall time, its verdict and least remaining; the first call's import time apart; which neighbour search
   ran (scipy's tree or the brute force). The draws must give the same verdicts as on ws1 (recorded in the fixture's
   header), else the step fails.
2. **SLAM replay, 0.5 and 0.8.** `deploy/slurm/slam_cost_replay.sbatch` run with bash (no Slurm: no wall budget),
   once per record and window, one at a time:
   - records: two Isaac riib runs from `test_runs/slam_window_pr2/` at 0.5 -- clean `line_2` s39 and S3 s41 (the start
     spin) -- their `slam_records.json` and `slam_log.npz` (11 MB a run);
   - params: the online YAML as is (0.5) and with `correlation_search_space_dimension=0.8` through the script's own
     `SETS` (the same file PR-2's `slam_toolbox_isaac_online_mapping.yaml` is, by its unit test);
   - `SLAM_IMAGE` = the Jetson's arm64 tag (`deploy/ros2/scan_image_base.txt`'s arm64 base, as
     `real_slam_launch.default_image` reads it), `VENV_PY` = the Jetson's `.venv`,
     slam_toolbox and the driver each on one core (`taskset` around the script picks the two), lockstep
     (`slam_remap_drive.py --noise-seed <the run's seed>`), then `tools/slam_cost_summary.py`.
   The numbers: `slam_cost_summary.py`'s keyframe `slam_wall_s` (mean, maximum, tail mean) and the keyframe count,
   against the live link's 1.0 s reply deadline (`slam_link.AsyncSlamLink` `deadline_s`). The same two records and
   two windows are replayed on ws1 with the same script (`sbatch`, 2 CPUs, before the PR) as the reference, so the
   day's numbers read as a ratio against ws1 on identical input, not against a guess.

## 3. Order-sheet row

`docs/plans/2026-12-09-truck-day-order-sheet.md`, after ⑨: **⑨b** Jetson compute cost -- laptop
`HW_DAY=<day> bash tools/hwday/jetson_compute_cost.sh run` (after `prep` the day before) -- pass: exit 0 and the
summary copied back (numbers to the lead; no performance pass or fail on the day).

## 4. Tests

- `insert_depth_bench.py`: the fixture loads; the output's keys; with scipy blocked it reports the brute force; a
  verdict differing from the fixture's header fails.
- The shell: `bash -n`; `prep` / `run` argument refusals; the SETS line sets the window and nothing else (the YAML
  written by the script against the mapping YAML, key by key).

## 5. Not in this PR

- Localization at 0.8 (PR-3's real question): it needs a map bundle matching the record's scene on the Jetson. The
  scan matcher's correlation search is the same code in both modes, so the mapping numbers bound it; a localization arm
  is PR-3's.
- Real A2M12 scans: no recorded real insertion exists yet. The real survey record's scans could replace the Isaac
  records once one exists on the Jetson.

## 6. Self-review

(Codex plan review to follow.)
