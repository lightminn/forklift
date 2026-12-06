# The survey build on the Jetson (hardware day) -- image, prebuilt dumper, low-priority runner (2026-12-07)

Owner: real-survey-map session. Lead assignment 2026-12-07 (remaining-work list item 4): a ROS image with the same
slam_toolbox 2.8.5, a prebuilt `slam_graph_dump`, and `deploy/survey/real_survey_build.sh` with Jetson paths, `nice`
and `--cpus 2`. Hardware day budget: 236 min; the survey build should run on the truck's computer beside the console
without taking it over.

## 1. What is there (read 2026-12-07)

- slam_toolbox: ws1's amd64 base `forklift/ros2-dev:jazzy` (sha256:e7c29c2a...) has `ros-jazzy-slam-toolbox
  2.8.5-1noble.20260905.070219`; the arm64 base `forklift/ros2-dev:jazzy-arm64-738215dc` (sha256:43925688...) and the
  arm64 scan image `forklift/ros2-scan:jazzy-s9e3a4ab1-arm64` have `2.8.5-1noble.20260916.104732`. Same upstream
  release, different apt builds; the build reports carry the image id and `slam_toolbox_version.txt`, so the two are
  never mixed silently. No new image build is needed for the version.
- The operating launcher (`live/real_slam_launch.default_image`) picks the base by architecture from
  `deploy/ros2/scan_image_base.txt` (arm64 -> `forklift/ros2-dev:jazzy-arm64-738215dc`). The survey runner still
  defaults to `IMAGE=forklift/ros2-dev:jazzy` (amd64).
- The hardware-day tarball `data/hwday/ros2-scan-jazzy-s9e3a4ab1-arm64.tar.zst` is `docker save` of the scan tag only
  (`tools/scan_image_build_arm64.sh:44`): after `docker load` on the Jetson the base tag the launcher and the survey
  need does not exist (the layers do).
- `slam_graph_dump` is compiled inside the image on first use (`tools/slam_bundle_container.sh`, g++ against
  `libkartoSlamToolbox`), cached in `GRAPH_DUMP_CACHE/<key>`, key = first 16 hex of sha256(`tools/slam_graph_dump.cpp`
  bytes + image id) (`real_survey_build.sh`). `docker load` keeps the image id, so a dumper built for the arm64 base on
  the laptop under qemu has the key the Jetson computes.
- The runner pins containers with `--cpuset-cpus "$(taskset -cp $$)"` (ws1's Slurm allocation) and runs host steps at
  normal priority.

## 2. Changes

1. **Image on the Jetson.** The runner's default image comes from the same table as the launcher (`IMAGE` unset ->
   the architecture's row of `scan_image_base.txt`; a `real_survey_build.py image` subcommand that calls
   `real_slam_launch.default_image`, so the two never disagree). The arm64 tarball carries both tags:
   `scan_image_build_arm64.sh` saves `"$tag" "$base"` (shared layers, about the same size). The existing tarball is
   re-saved, not rebuilt.
2. **Prebuilt dumper.** `tools/slam_graph_dump_prebuild.sh IMAGE OUTDIR` runs the same g++ line in the image (qemu on
   the laptop for arm64) and writes `OUTDIR/<key>/slam_graph_dump` with the runner's key, plus `build.log` and the
   key's inputs. Output under `data/hwday/slam_graph_dump/` (beside the tarball, not tracked). On the Jetson it is
   copied into `~/.cache/forklift/slam_graph_dump/` (the runner's default cache); a wrong key just compiles once as
   today.
3. **Runner profile.** New environment knobs, defaults unchanged on ws1:
   - `CPU_LIMIT=<n>`: containers get `--cpus <n>` instead of `--cpuset-cpus`.
   - `NICE=<n>`: host steps run under `nice -n <n>`, and each container's command is wrapped in `nice -n <n>`.
   - On aarch64 with neither set: `CPU_LIMIT=2`, `NICE=10` (the Jetson profile), printed in the log head.
   - `VENV_PY` default stays `python3`; the field sheet gives the Jetson's interpreter.
4. **Field sheet.** `docs/plans/2026-12-03-real-survey-field-sheet.md` gets the Jetson setup lines: `docker load` of
   the tarball (both tags present: `docker image inspect` of each), the dumper copy, the docker group, `/run/user/<uid>`
   present, then `real_survey_build.py all` as on ws1.

## 3. Tests

- Runner profile: with a fake `docker` on PATH (as the existing runner tests), aarch64 detection (`uname -m` stubbed)
  gives `--cpus 2` and the `nice` prefix; ws1 defaults keep `--cpuset-cpus`; explicit knobs win.
- `image` subcommand equals `real_slam_launch.default_image` for amd64 and arm64.
- Prebuild key equals the runner's key for the same file and image id.
- No Jetson run is possible before the hardware day; the arm64 dumper build under qemu is the one live check.

## 4. Open points

1. `--cpus 2` and `nice 10` are starting values; the survey build's time on 2 cores (ws1 runs it on a Slurm
   allocation) is unmeasured -- the hardware-day plan should allow for it.
2. Memory: three containers are never up together (bridge, read-back and L4 run in turn), each `--memory 3g`, on an
   8 GB board with the console running; to be watched, not changed.

## 5. Self-review

(to be filled)
