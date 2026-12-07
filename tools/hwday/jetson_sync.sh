#!/usr/bin/env bash
# 12-07: the code (and the survey build's dumper) to the truck's Jetson, nothing else -- the light form of jetson_prep.sh
# (no venv install, no image load), for a lidar.yaml written on the day or any change after the morning prep.
#   HW_DAY=<date> bash tools/hwday/jetson_sync.sh
# The Jetson's ~/forklift is not a git checkout: jsync writes this checkout's tracked files over it (uncommitted edits
# included), so bring this checkout to main first (tools/hwday/sync_main.sh). The dumpers under
# data/hwday/slam_graph_dump/<key>/ (tools/slam_graph_dump_prebuild.sh) go to the Jetson's
# ~/.cache/forklift/slam_graph_dump/<key>/, where the survey build looks for them. Ends with both sides' lidar.yaml
# sha256 and exits 1 when they differ.
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
echo "repo -> ~/forklift ($(cd "$HW_REPO" && git rev-parse --short HEAD))"
jsync
dumps="$HW_REPO/data/hwday/slam_graph_dump"
if [[ -d "$dumps" ]] && find "$dumps" -mindepth 2 -maxdepth 2 -name slam_graph_dump -perm -u+x | grep -q .; then
  tar -C "$dumps" -cf - . | jssh 'mkdir -p ~/.cache/forklift/slam_graph_dump && tar -xf - -C ~/.cache/forklift/slam_graph_dump'
  jssh 'find ~/.cache/forklift/slam_graph_dump -mindepth 2 -maxdepth 2 -name slam_graph_dump -perm -u+x' | sed 's/^/dumper: /'
else
  echo "no dumper under data/hwday/slam_graph_dump (tools/slam_graph_dump_prebuild.sh): the survey build will need one"
fi
here="$(sha256sum "$HW_REPO/config/real/lidar.yaml" | cut -d' ' -f1)"
there="$(jssh 'sha256sum ~/forklift/config/real/lidar.yaml' | cut -d' ' -f1)"
echo "lidar.yaml laptop $here"
echo "lidar.yaml jetson $there"
[[ "$here" == "$there" ]] || { echo "lidar.yaml differs" >&2; exit 1; }
echo "synced"
