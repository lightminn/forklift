# Riibotics scene runs

`riib_scene.sbatch` runs one Riibotics demo scene (`tools/riibotics_isaac_scenes.py`) as an Isaac autonomous
mission on a Slurm node. It keeps no host paths: the caller passes the code checkout, the scene files, the base
scene, the URDF and the interpreters as environment variables (see the script's header).

## Defaults (user decision 2026-10-22)

| Switch | Default | What it does | Regression choice |
|---|---|---|---|
| `MODE` | `slam` | far recognition with the learned proposals, SLAM feedback through the slam_toolbox bridge, D7 docking | `truth`: truck and pallet poses as truth, no camera, no SLAM |
| `NEAR` | `on` | PR #88 near re-capture: `--near-capture-expected on --near-capture-lower waive --near-capture-redraw always --near-capture-redraw-lateral-m 0.10` (`waive` since 2026-10-27: the lower band does not gate, a pallet without a bottom deck is a pick target; earlier runs used `waive_far_confirmed`) (only in `slam`: they need the perception target) | `off`: the runner's own defaults |
| `MARKERS` | `on` | `line_*` / `random_*` run their slot-marker copy `<scene>_m.json` (PR #99, `docs/plans/2026-10-22-open-zone-docking.md`) | `off`: the plain scene |
| `RACK` | `on` | `aisle` / `aisle_out` run their rack copy `<scene>_rack.json` — rack uprights, 0.58 m slot gaps, 0.20 m back gap (`docs/plans/2026-10-22-riibotics-aisle.md` D-A, D-C) | `off`: the plain scene (0.15 m back gap, no uprights) |
| `KEEPOUT` | `0.15` for the aisle's rack copy (`aisle_rack`), `0` for every other scene | at `0` the planner plans as before; the rack aisle's default follows the same-window comparison in `docs/validation/2026-10-24-start-band-release.md` (rack aisle, release off, within the same batches: transports passed 0/9 at `0` against 7/14 at `0.15`; trailer no gain) | any value overrides it; `0.15`: `--lidar-keepout-m`, the planner's searches keep the props taller than the LiDAR plane this much wider on each side, the fixed straights keep them at their size, a loaded transport starting inside the band backs out straight first (`docs/plans/2026-10-23-planner-permission-clearance.md` P1c) |
| `BOTTOM_DECK` | `off` | no bottom-deck check (user decision 2026-12-03: not in the brief or the company's asks, about 80 s, 30 m and 11 direction changes per pallet, the closed shelf it guards against rare on site; `auto` was the default from 2026-11-19) | `auto`: `--bottom-deck-check structure` on line / random on their side-room copy (taken by `SIDE=auto`) in the slam mode with no second near capture, near tracking, pocket check, repeated captures, live run or boundary record in `EXTRA_ARGS`; off elsewhere on the original scene (aisle, trailer, conveyor: their side stands are blocked), the reason in `riib_defaults.txt`. A finished line / random cycle takes 73-86 s of simulated time more (about +50 %, `docs/validation/2026-11-19-bottom-deck-structure-isaac.md`); a folder without the copies keeps the originals and the check off; `structure` / `on`: the check asked for, refused before Isaac where the runner cannot run it (`docs/plans/2026-11-18-bottom-deck-structure-default.md`) |
| `SIDE` | `auto` | the side-room copy only when `BOTTOM_DECK=auto` turns the check on | `on`: the copy without the check (a paired off arm); `off`: never the copy |
| `ENCODER_MODEL` | `team_spec_quantized` | the SLAM odometry's encoders: the joint-angle model (MT6701 counts, KTH7801 steering; `docs/plans/2026-10-25-team-spec-default.md`), with its own odometry age table in the obstacle layer | `reported`: the engine's joint velocities, the model of every Riibotics result before 2026-10-25 -- for comparisons with those, never mixed with the default's |
| `GYRO` | `off` | the odometry heading from the steering angles | `measured`: the heading from the simulated D435i gyro on the model fitted to the 2026-10-23 static IMU record, with that model's age table (`docs/validation/2026-10-27-gyro-model-d435i-static.md`) -- T2's exploratory C1 arm, not an adoption; needs MODE=slam, team-spec encoders, NOISE=const |
| `LAYER_BUDGET` | `config/layer_latency_budget.yaml` | the obstacle layer's latency budget (`--layer-latency-budget`; `docs/plans/2026-11-11-layer-latency-budget.md`, the lead's decision 2026-11-11): B = 0.10 s closed into the stopping latency and the FREE use age, a watchdog stopping the truck when a layer result is later than B and ending the mission as `layer_latency_exceeded` after a 1.0 s stop; a file apart from the obstacle-layer one, so the survey bundles still match. Records made before this default (2026-11-11) ran without the budget: a comparison's two arms use the same LAYER_BUDGET, and results with and without it are not mixed | `off`: no budget, as every record before it |
| `NOISE` | `const` | the obstacle layer `config/obstacle_layer_single_team_spec.yaml` (σ 0.02, cut 0.06 m at every range; `config/obstacle_layer_single.yaml` with `ENCODER_MODEL=reported`) | `a2`: `config/obstacle_layer_single_a2_team_spec.yaml` (`config/obstacle_layer_single_a2.yaml` with `ENCODER_MODEL=reported`) -- LiDAR range noise σ = acc/2 cut at max(0.02, 1.5·acc) of the true range and the grid's range bound from the measured range, from Slamtec's A2 spec rows (read as ±2σ, a design assumption; P3a). The same scan feeds SLAM and the scan docking, whose acceptance under it is not settled (`docs/validation/2026-10-24-p3a-a2-range-bound.md`) |
| `START_BAND` | `off` | `--start-band-release off` | `on`: an occupied cell the stopped truck already stands within the permission's own start inflation of (0.02 m) does not block moving away from it -- `docs/plans/2026-10-24-start-band-release.md`; off by default: no gain on the trailer and one actual load overlap in the rack aisle with it on (`docs/validation/2026-10-24-start-band-release.md`) |
| `ESCAPE_START` | `off` | `--escape-start-release off` | `on`: the P6 scene replan's straight escape passes the trigger's rectangles the stop already stands within the sweep pad of (0.01 m, not overlapping) while it moves away from them; the end region and the final permit still count them and the drive permission keeps its own start rule (unlike `START_BAND`) -- `docs/plans/2026-10-25-escape-start-release.md` |
| `LOW_CLEARANCE` | `on` | `--low-clearance-guard on`: the props below the LiDAR plane, which the drive permission never sees, are watched along the stop arc of the estimated pose against the leg's planned clearance, and the wheel speed is capped before it is used up -- `docs/plans/2026-10-25-low-clearance-guard.md`; on by default: no low-prop overlap and no fewer completions in the on/off comparison (`docs/validation/2026-10-25-low-clearance-guard.md`) | `off`: as every earlier run |
| `RESTART_CONFIRM` | `3` | `--restart-confirm-scans 3`: after the permission stops the truck for an occupied cell, its output stays at zero until every clearing sensor has given 3 new scans in a row on which the raw limit is positive -- `docs/plans/2026-10-25-restart-confirmation.md`; 3 by default: it held the stops it armed on in the rack aisle with no new failure and no fewer completions (`docs/validation/2026-10-26-restart-confirmation.md`) | `0`: as every earlier run; `N`: another count |

trailer and conveyor have no copy and run as they are; aisle and aisle_out run their rack copy unless `RACK=off`.
Write the scene files with the marker and rack copies first:

    python tools/riibotics_isaac_scenes.py --output <scene dir> --slot-markers --rack --side-room

`--surfaces` adds the lift-height scenes `conveyor_raised` (both conveyor cells on 0.13 m supports) and
`aisle_rack_level` (floor pick, 0.13 m rack deck drop) of `docs/plans/2026-12-03-lift-height-surfaces.md` 4. Stage 1
runs them in batch only, `MODE=truth` until the perception support evidence (A2b) lands; the runner freezes the job's
lift plan from the scene's supports and refuses its unsupported combinations before Isaac (plan 7). The per-scene
defaults key on `aisle_rack`, so `aisle_rack_level` names them: `KEEPOUT=0.15` (and `SHORT_CUSP_ARC=0.6,1.0` once it
runs in the slam mode).

`--side-room` adds the line / random side-room copies (`<scene>[_m]_side.json`, the hall box grown on +y only) that
`BOTTOM_DECK=auto` (an option, off by default) runs the bottom-deck `structure` check on (`docs/plans/2026-11-18-bottom-deck-structure-default.md`);
a folder without them keeps the originals and the check off (`auto_off:no_side_copy_file` in `riib_defaults.txt`).

The sim-only docking option (`--docking-acceptance precision`) and the trailer exit prefix (`--exit-clearance-m`) stay
off; pass them through `EXTRA_ARGS` when a run needs them. `DRY_RUN=1` prints the runner's arguments and starts nothing
(`tests/unit/tools/test_riib_scene_launcher.py` checks them against the runner's parser).

The job asks for `shard:2`: Isaac with the learned proposal worker peaked at 3.9 GB of a 4 GB shard (PR #98). A
`MODE=truth` run can ask for one shard with `sbatch --gres=shard:1`.
