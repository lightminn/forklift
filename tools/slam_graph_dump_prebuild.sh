#!/bin/bash
# Build the read-back's slam_graph_dump for the Jetson ahead of the hardware day, on the laptop under qemu
# (docs/plans/2026-12-07-jetson-survey-runtime.md 2.3): in the arm64 ROS image the operating launcher uses there, with
# the shared key and compile line (tools/slam_graph_dump_build.sh), then the binary is run in the same image and must
# print its usage and exit 2 (a cache hit is otherwise used as it is).
#   bash tools/slam_graph_dump_prebuild.sh [IMAGE] [OUT_ROOT]
#   IMAGE default: the arm64 row of deploy/ros2/scan_image_base.txt; OUT_ROOT default data/hwday/slam_graph_dump.
# Writes OUT_ROOT/<key>/slam_graph_dump (mode 755) and OUT_ROOT/<key>/image_id. On the Jetson it goes to
# ${XDG_CACHE_HOME:-$HOME/.cache}/forklift/slam_graph_dump/<key>/ (the runner's default cache). Several minutes under
# qemu, at nice 19.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$repo_root"
image="${1:-$(python3 -c 'import sys; sys.path.insert(0, "src"); from forklift_core.live.real_slam_launch import default_image; print(default_image(machine="aarch64"))')}"
out_root="${2:-data/hwday/slam_graph_dump}"
image_id="$(docker image inspect -f '{{.Id}}' "$image")"
[[ "$(docker image inspect -f '{{.Architecture}}' "$image")" == arm64 ]] || { echo "$image is not arm64" >&2; exit 1; }
key="$(bash tools/slam_graph_dump_build.sh key tools/slam_graph_dump.cpp "$image_id")"
out="$out_root/$key"
mkdir -p "$out"
out="$(cd "$out" && pwd -P)"
# compiled and checked in a folder of its own beside the result; published only after the usage check passed (a
# binary that failed it never reaches the cache path, and an earlier good one stays)
work="$(mktemp -d "$out/.build.XXXXXXXX")"
trap 'rm -rf "$work"' EXIT
echo "building slam_graph_dump in $image ($image_id) -> $out" >&2
nice -n 19 docker run --rm --platform linux/arm64 --network none -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$repo_root:/workspace:ro" -v "$work:/out" "$image_id" \
  bash /workspace/tools/slam_graph_dump_build.sh build /out/slam_graph_dump /out/dump_build.log
rc=0
usage="$(docker run --rm --platform linux/arm64 --network none -u "$(id -u):$(id -g)" -v "$work:/out:ro" "$image_id" \
  /out/slam_graph_dump 2>&1)" || rc=$?
[[ "$rc" == 2 && "$usage" == *"usage: slam_graph_dump"* ]] \
  || { echo "the built binary did not print its usage with exit 2 (exit $rc): $usage" >&2; exit 1; }
printf '%s\n' "$image_id" > "$work/image_id"
mv -f "$work/dump_build.log" "$out/dump_build.log"
mv -f "$work/image_id" "$out/image_id"
mv -f "$work/slam_graph_dump" "$out/slam_graph_dump"
echo "$key $image_id $out/slam_graph_dump"
