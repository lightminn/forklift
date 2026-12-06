#!/usr/bin/env bash
# The A2M12 driver image for the Jetson (arm64), cross-built on the laptop under qemu (as on 2026-11-16, 202 s), then
# saved for the LAN copy the hwday scripts load (7a-3 plan 5):
#   bash tools/scan_image_build_arm64.sh [OUT folder, default data/hwday/scan_image_<date>]
# The tag is config/real/lidar.yaml scan_image.arm64; it is computed from the inputs (tools/scan_image.py) and the
# build stops before it starts when lidar.yaml names another. The image build runs the SDK's arrival test under qemu
# and fails with it. Records in OUT: build.log, image.txt (ID), arch.txt, ctest.txt, built.txt; the tarball goes to
# data/hwday/<tag>.tar.zst. The base is the arm64 one deploy/ros2/scan_image_base.txt records (part of the tag's
# inputs); the build stops unless its reference has that ID here.
# Minutes of laptop load: tell the lead before running it. The build is held to SCAN_BUILD_CPUS cpus (default 2) and
# SCAN_BUILD_MEM memory (default 3g) at nice 19 so the laptop stays usable. Without the buildx plugin (the laptop as
# on 2026-12-07) it falls back to the classic builder, which runs the same Dockerfile (no BuildKit-only syntax in it).
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$repo_root"
tag="$(python3 tools/scan_image.py check --arch arm64)"
tarball="data/hwday/$(python3 tools/scan_image.py tarball --arch arm64)"
read -r base base_id < <(python3 tools/scan_image.py base --arch arm64)
have="$(docker image inspect -f '{{.Id}}' "$base")"
[[ "$have" == "$base_id" ]] || { echo "base $base is $have here, not $base_id" >&2; exit 1; }
pinned="forklift/ros2-dev:scanbase-${base_id:7:16}"  # made from the ID: it cannot move before the build uses it
docker tag "$base_id" "$pinned"
out="${1:-data/hwday/scan_image_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$out" data/hwday
echo "building $tag over $base (records in $out)" >&2
cpus="${SCAN_BUILD_CPUS:-2}"
mem="${SCAN_BUILD_MEM:-3g}"
if docker buildx version > /dev/null 2>&1; then
  nice -n 19 docker buildx build --platform linux/arm64 --build-arg "BASE_IMAGE=${pinned}" \
      -f deploy/ros2/Dockerfile.scan -t "$tag" --load deploy/ros2 > "$out/build.log" 2>&1
else
  echo "no buildx plugin: classic builder, cpus 0-$((cpus - 1)), memory $mem" | tee "$out/builder.txt" >&2
  DOCKER_BUILDKIT=0 nice -n 19 docker build --platform linux/arm64 --cpuset-cpus "0-$((cpus - 1))" --memory "$mem" \
      --memory-swap "$mem" --build-arg "BASE_IMAGE=${pinned}" -f deploy/ros2/Dockerfile.scan -t "$tag" deploy/ros2 \
      > "$out/build.log" 2>&1
fi
docker image inspect -f '{{.Id}}' "$tag" > "$out/image.txt"
docker image inspect -f '{{.Architecture}}' "$tag" > "$out/arch.txt"
[[ "$(cat "$out/arch.txt")" == arm64 ]] || { echo "built for $(cat "$out/arch.txt"), not arm64" >&2; exit 1; }
docker run --rm --platform linux/arm64 --entrypoint cat "$tag" /opt/sllidar_ws/forklift_ctest.txt > "$out/ctest.txt"
grep -q "all checks passed" "$out/ctest.txt"
grep -q "forklift_ranges_test: all passed" "$out/ctest.txt"
[[ "$(grep -c '100% tests passed, 0 tests failed out of 1' "$out/ctest.txt")" == 2 ]]
SCAN_BUILD_CPUS="$cpus" SCAN_TARBALL="$tarball" bash tools/scan_image_save_arm64.sh  # the scan tag and its base (Jetson plan 2.2)
echo "$tag $(cat "$out/image.txt") arm64 $tarball $(date -Is)" | tee "$out/built.txt"
