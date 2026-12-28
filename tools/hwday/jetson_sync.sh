#!/usr/bin/env bash
# 12-07: the code (and the survey build's dumper) to the truck's Jetson, nothing else -- the light form of jetson_prep.sh
# (no venv install, no image load; the searches compiled for the new files), for a lidar.yaml written on the day or any change after the morning prep.
#   HW_DAY=<date> bash tools/hwday/jetson_sync.sh
# Run it from the checkout that holds the preparation files (data/hwday/: the dumper, the image tarball) -- the main
# checkout; a worktree has no data/hwday. The Jetson's ~/forklift is not a git checkout: jsync writes this checkout's
# tracked files over it (uncommitted edits included), so bring this checkout to main first (tools/hwday/sync_main.sh).
# The dumpers under data/hwday/slam_graph_dump/<key>/ (tools/slam_graph_dump_prebuild.sh) go to the Jetson's
# ~/.cache/forklift/slam_graph_dump/<key>/; then the Jetson computes the key the survey build will look for (the
# build's image and the dumper source, deploy/survey/real_survey_build.sh) and checks that dumper is there.
# Ends with both sides' lidar.yaml sha256. Exit 0 and "synced" only when the hashes agree and the dumper is ready;
# exit 1 otherwise (the code is synced either way).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
echo "repo -> ~/forklift ($(cd "$HW_REPO" && git rev-parse --short HEAD))"
jsync
fails=()
# the fast searches compiled again for the files just written (about a minute; seconds when they are as they were): else
# the console's first start, and the truck's first look on the map, wait for it with somebody before the page
echo "compiling for the first start (up to a minute or two)"
jssh 'cd ~/forklift && PYTHONPATH=src .venv/bin/python tools/hwday/runtime_env_check.py' \
  || echo "WARN  the searches are not compiled or slow (above): the first start and the first look take longer"
# the start scripts the hub runs are copies under ~/.config, not ~/forklift's own (2026-12-28: 12-22's was still run);
# taken at the console's next start. A truck without the hub installed is left as it is
jssh 'if [ -e ~/.config/forklift-console/console_run.sh ]; then bash ~/forklift/deploy/jetson/console_mode.sh install; fi' \
  || { echo "FAIL  the console's start scripts were not renewed" >&2; fails+=(start_scripts); }
dumps="$HW_REPO/data/hwday/slam_graph_dump"
if [[ -d "$dumps" ]] && find "$dumps" -mindepth 2 -maxdepth 2 -name slam_graph_dump -perm -u+x | grep -q .; then
  tar -C "$dumps" -cf - . | jssh 'mkdir -p ~/.cache/forklift/slam_graph_dump && tar -xf - -C ~/.cache/forklift/slam_graph_dump'
else
  echo "no dumper under $dumps (run this from the main checkout, or tools/slam_graph_dump_prebuild.sh)"
fi
# the key the build computes on the Jetson, and whether that dumper is there (Codex office-survey r1 P2-3)
if ready="$(jssh 'cd ~/forklift && export DOCKER_HOST=unix:///var/run/docker.sock && img=$(.venv/bin/python tools/real_survey_build.py image) && id=$(docker image inspect -f "{{.Id}}" "$img") && key=$(bash tools/slam_graph_dump_build.sh key tools/slam_graph_dump.cpp "$id") && test -x ~/.cache/forklift/slam_graph_dump/$key/slam_graph_dump && echo "$key ($img)"')"; then
  echo "dumper ready: $ready"
else
  echo "FAIL  the survey build's dumper is not on the Jetson for its image (load the image: jetson_prep.sh; build the dumper: tools/slam_graph_dump_prebuild.sh)" >&2
  fails+=(dumper)
fi
here="$(sha256sum "$HW_REPO/config/real/lidar.yaml" | cut -d' ' -f1)"
there="$(jssh 'sha256sum ~/forklift/config/real/lidar.yaml' | cut -d' ' -f1)"
echo "lidar.yaml laptop $here"
echo "lidar.yaml jetson $there"
[[ "$here" == "$there" ]] || { echo "FAIL  lidar.yaml differs" >&2; fails+=(lidar.yaml); }
if (( ${#fails[@]} )); then echo "NOT SYNCED: ${fails[*]}"; exit 1; fi
echo "synced"
