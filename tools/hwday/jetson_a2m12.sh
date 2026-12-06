#!/usr/bin/env bash
# 11-17 (plan B6): the A2M12 on the Jetson (move its USB cable from the laptop to the Jetson first).
#   bash tools/hwday/jetson_a2m12.sh [minutes, default 3]
# Needs docker on the Jetson (jetson_info.sh says): loads the arm64 scan image config/real/lidar.yaml scan_image names
# (built on the laptop by tools/scan_image_build_arm64.sh, saved as data/hwday/<its tag>.tar.zst) once, then runs
# tools/hwday/a2m12_run.sh there and copies the results back. Without docker it stops: installing docker is the user's
# call (lead 2026-11-16). No tarball of that tag, no run (an older image is never loaded in its place).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
minutes="${1:-3}"
img="$(python3 "$HW_REPO/tools/scan_image.py" configured --arch arm64)" || exit 2
tarball="$HW_REPO/data/hwday/$(python3 "$HW_REPO/tools/scan_image.py" tarball --arch arm64)" || exit 2
jssh 'command -v docker >/dev/null && docker info >/dev/null 2>&1' \
  || { echo "docker missing on the Jetson, or this user cannot use it: skip (A2M12 measured on the laptop); ask the user before installing docker"; exit 3; }
if ! jssh "docker image inspect $img >/dev/null 2>&1"; then
  [[ -e "$tarball" ]] || { echo "no $tarball: build it with tools/scan_image_build_arm64.sh first" >&2; exit 2; }
  echo "loading $img onto the Jetson (about 560 MB over the LAN) ..."
  if jssh 'command -v zstd >/dev/null'; then jssh 'zstd -dc | docker load' < "$tarball"
  else zstd -dc "$tarball" | jssh 'docker load'; fi
fi
jsync
rc=0
jssh "cd ~/forklift && bash tools/hwday/a2m12_run.sh jetson $minutes" > "$HW_OUT/a2m12_run.txt" 2>&1 || rc=$?
# 2026-12-07 (scan mode plan 2-5, Codex r1 P2-4): the mode the Jetson's synced lidar.yaml names, read back from the
# node there (10 s, sdk source, a fresh driver start) -- a warning and a hint only, never this script's exit; its own
# failure is a separate warning below. The installed service's mode is jetson_scan_mode.sh's, before the bench.
mrc=0
jssh "cd ~/forklift && bash tools/hwday/a2m12_mode.sh jetson" > "$HW_OUT/a2m12_mode.txt" 2>&1 || mrc=$?
mkdir -p "$HW_REPO/data/a2m12_check"
if ! jssh 'cd ~/forklift/data/a2m12_check && tar -cf - 2026-11-17_jetson' | tar -xf - -C "$HW_REPO/data/a2m12_check"; then
  echo "FAIL  copying the results back failed" >&2; rc=1
fi
tail -15 "$HW_OUT/a2m12_run.txt"
grep -E '^(scan mode|WARNING|switch with)' "$HW_OUT/a2m12_mode.txt" || echo "scan mode: no verdict (see $HW_OUT/a2m12_mode.txt)"
(( mrc == 0 )) || echo "WARNING: the Jetson mode check exited $mrc (3 no scan, 4 no verdict): see $HW_OUT/a2m12_mode.txt"
exit "$rc"
