#!/usr/bin/env bash
# image_ok.sh <commit an image was built at> [<ref>, HEAD]: IMAGE_OK when nothing the normal board image is built from has
# changed between the two; otherwise the changed files and exit 1. Laptop, from the repository; it builds nothing.
# Not in that image: firmware/plant (the vehicle model, compiled into the HIL image only), firmware/tools/mcu_model.c (the
# laptop's model) and the host tests (boards/weact_h743/CMakeLists.txt; the .d files of the build at 058c95572). In it: the
# vehicle header, from vehicle.yaml, the chassis model that names and the generator's own modules; the two records' hashes.
set -euo pipefail
cd "$(dirname "$0")/../.."
base=$(git rev-parse --verify "$1^{commit}") head=$(git rev-parse --verify "${2:-HEAD}^{commit}")
changed=$(git diff --name-only "$base" "$head" -- firmware ':!firmware/plant' ':!firmware/tools/mcu_model.c' \
    ':(exclude,glob)firmware/**/test/**' ':(exclude,glob)firmware/**/*.md' \
    config/real/vehicle.yaml sim/models/dls08_measured/parameters.yaml tools/real_vehicle_header.py \
    src/forklift_core/plant/real_vehicle.py src/forklift_core/plant/real_lift.py \
    src/forklift_core/localization/wheel_odometry.py src/forklift_core/_validation.py \
    docs/validation/2026-11-16-ipropi-protection-record.md docs/validation/2026-11-18-estop-waiver-record.md)
[ -z "$changed" ] && echo IMAGE_OK || { echo "IMAGE CHANGED since $1:"; echo "$changed"; exit 1; }
