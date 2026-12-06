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

## 2. Changes (v2, after Codex plan round 1)

1. **Image on the Jetson.** The runner's default image comes from the same table as the launcher (`IMAGE` unset -> a
   `real_survey_build.py image` subcommand that returns `real_slam_launch.default_image()`), so the build, its L4
   container and the operating launcher use one image id (the report compares build and L4 ids, the launcher warns on
   another). A `FORKLIFT_SLAM_IMAGE` set for operation must then be the build's `IMAGE` too (field sheet).
2. **Tarball with both tags, repacked apart from the build.** `tools/scan_image_save_arm64.sh` (new, no build): checks
   the local scan tag and the arm64 base's id against `scan_image_base.txt`, then `docker save "$tag" "$base"` through
   zstd into a temporary file, renamed over `data/hwday/<scan tarball name>` (the name the prep scripts already compute;
   the old one-tag file is replaced, regenerable). `scan_image_build_arm64.sh` calls it for its own save step.
   `jetson_prep.sh` and `jetson_a2m12.sh` share one readiness condition -- the scan tag present **and** the base tag's
   `.Id` equal to the table's -- checked first (a reuse with a wrong base is not "already loaded"), then a load when it
   fails, a stop if the load fails (the shared loader's remote `info`, `inspect` and `load` name the daemon with `docker -H unix:///var/run/docker.sock`,
   since an exported `DOCKER_HOST` does not travel through `jssh`; it returns non-zero explicitly, not through `set -e`, and the remote
   `zstd -dc | docker load` runs under `set -o pipefail`), and the same condition again after it (an old one-tag archive leaves the base
   missing: not ready). The image name and tarball lookups move into one `jetson_lib.sh` function; the tests that look
   for the `configured`/`tarball` calls in the two scripts follow it.
3. **Prebuilt dumper, one key and one compile line.** The key (first 16 hex of sha256 of the `.cpp` bytes followed by the
   full image id, no newline) and the g++ line move into `tools/slam_graph_dump_build.sh` (key / build subcommands),
   called by `real_survey_build.sh`, `slam_bundle_container.sh` and the new prebuild. The prebuild runs the build in the
   arm64 base under qemu, then runs the binary there and expects its usage text and exit code 2 (a wrong executable on
   a hit is otherwise used as it is). The helper keeps today's behaviour for the uncached caller (the simulation's
   `slam_survey.sbatch` with a read-only `/workspace` and no `SLAM_GRAPH_DUMP`): default `/tmp/build/slam_graph_dump`,
   `dump_build.log`, exit 4 on a compile failure, and the cache file replaced atomically; the runner stops when the key
   cannot be computed (no empty key under the cache root). Output `data/hwday/slam_graph_dump/<key>/slam_graph_dump` (mode 755); the Jetson
   copy goes to `${XDG_CACHE_HOME:-$HOME/.cache}/forklift/slam_graph_dump/<key>/`.
4. **CPU on the Jetson.** Containers keep `--cpuset-cpus "$CPUS"` (the Slurm allocation on ws1, all cores on the Jetson)
   and get `--cpus "$CPU_LIMIT"` added when `CPU_LIMIT` is set; on aarch64 it defaults to 2. The containers' commands are
   **not** wrapped (the L4 container's `Cmd`, entrypoint and mounts must stay exactly what the report checks). Priority
   is set once in the field command: `nice -n 10 .venv/bin/python tools/real_survey_build.py all ...` (the whole `all`,
   its copies and the erase check included; the runner and its host steps inherit it).
5. **Field sheet** (`docs/plans/2026-12-03-real-survey-field-sheet.md`): load (both tags, base id checked), the dumper
   copy and its usage run, `export VENV_PY=~/forklift/.venv/bin/python`, `docker info` from a new login of the same
   user against the same local socket the launcher uses: `export DOCKER_HOST=unix:///var/run/docker.sock` before the prep,
   the load, the dumper run and the build (the runner's plain `docker` and the launcher both follow it, so no other
   docker context is left in the build), then `docker info`, `/run/user/<uid>` present (the operating launcher's), a survey root short enough that the
   longest socket the runner opens, the resolved `.../<name>_s<n>/b<k>/control/sock/slam.sock` for the build's `b<k>`,
   is at most 107 bytes (a one-line check on the sheet; `first`, `final` and `l4_sock` are shorter), the full
   command with its required arguments (`nice -n 10 "$VENV_PY" tools/real_survey_build.py all <survey dir>
   --site-layout <file> ...`), builds one at a time, and a first
   check with the truck stopped: the console running beside one representative build -- tick lateness, free RAM and
   swap, the build's time.

## 3. Tests

- Runner: the `docker run` lines carry `--cpuset-cpus "$CPUS"` always and `--cpus` only with `CPU_LIMIT`; aarch64
  (stubbed `uname -m`) defaults it to 2, an explicit value wins; the L4 container's `Cmd`, entrypoint and mounts as
  generated still pass the report's checks (`_bridge_command_is_the_runner_s`, `L4_MOUNTS`).
- `image` subcommand equals `real_slam_launch.default_image` for amd64 and arm64; the runner uses it when `IMAGE` is
  unset.
- The key from `slam_graph_dump_build.sh key` equals the old inline formula for a file and an id; the runner and the
  container call the shared script.
- The prep scripts' readiness with a stub `jssh`: both tags with the right base id (no load), both tags with a wrong
  base id (load, then the check), an old one-tag archive (base still missing after the load: not ready), a failed load
  (stop).
- The dumper helper's uncached call: `/tmp/build` default, `dump_build.log`, exit 4 on a failing compile.
- Live: the arm64 dumper built and run under qemu (usage, exit 2). No Jetson run before the hardware day.

## 4. Open points

1. `--cpus 2` is a quota, not a priority over the console; the first field check decides whether builds run beside the
   console or only when it is idle.
2. Memory: the build's containers run one at a time (`--memory 3g` each) beside the operating SLAM's own 3 g limit on an
   8 GB board; watched in the first field check, not changed.

## 5. Self-review

- Codex plan round 1 (1 P1, 3 P2, 2 P3): wrapping the L4 command in `nice` breaks the report's command check ->
  containers unwrapped, `nice` on the whole `all` (2.4); prep scripts skip a load when the scan tag exists -> load on
  either tag missing, base id checked, repack apart from the build (2.2); `--cpus` replacing the Slurm cpuset ->
  cpuset kept, quota added (2.4); `nice` and quotas do not guarantee console latency -> a first field check and builds
  one at a time (2.5, 4.1); P3: one shared key/compile script and a usage run (2.3); `VENV_PY`, `docker info`, short
  survey root on the sheet (2.5).
- Codex plan round 2 (no P1, 1 P2, 2 P3): readiness on reuse must check the base id too -> one condition before and
  after the load, with the wrong-base and one-tag cases tested (2.2); the dumper helper keeps the simulation's
  uncached behaviour and the runner stops without a key (2.3); the sheet gets the full command, the launcher's docker
  socket and the resolved 107-byte socket check (2.5).
- Codex plan round 3 (no P1, 1 P2, 2 P3): the longest socket is `control/sock/slam.sock`, so the sheet checks that
  one (2.5); `DOCKER_HOST` exported for prep, load, dumper and build (2.5); the loader returns failure explicitly and
  the remote load runs under `pipefail` (2.2).
- Codex plan round 4: no new P1/P2 (converged). P3 taken: the laptop-side loader names the Jetson's docker socket with
  `-H` (2.2).
