#!/bin/bash
# Save the arm64 scan image and its base in one tarball for the Jetson (docs/plans/2026-12-07-jetson-survey-runtime.md
# 2.2), without building: the scan tag config/real/lidar.yaml names must be in the local docker and the base tag must
# resolve to deploy/ros2/scan_image_base.txt's ID. The tarball (data/hwday/<scan tarball name>, or $SCAN_TARBALL) is
# written to a temporary beside it and renamed over the old one only when docker save and zstd both succeeded.
#   bash tools/scan_image_save_arm64.sh                (tools/scan_image_build_arm64.sh calls it after a build)
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$repo_root"
tag="$(python3 tools/scan_image.py configured --arch arm64)"
tarball="${SCAN_TARBALL:-data/hwday/$(python3 tools/scan_image.py tarball --arch arm64)}"
read -r base base_id < <(python3 tools/scan_image.py base --arch arm64)
docker image inspect "$tag" > /dev/null || { echo "no $tag here: build it with tools/scan_image_build_arm64.sh" >&2; exit 1; }
have="$(docker image inspect -f '{{.Id}}' "$base")" || { echo "no $base here" >&2; exit 1; }
[[ "$have" == "$base_id" ]] || { echo "base $base is $have here, not $base_id" >&2; exit 1; }
mkdir -p "$(dirname "$tarball")"
tmp="$(mktemp "$tarball.tmp.XXXXXXXX")"
trap 'rm -f "$tmp"' EXIT
docker save "$tag" "$base" | nice -n 19 zstd -T"${SCAN_BUILD_CPUS:-2}" -q -f -o "$tmp"
mv -f "$tmp" "$tarball"
trap - EXIT
echo "$tarball: $tag + $base ($base_id)"
